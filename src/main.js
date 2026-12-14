import * as THREE from 'three';
import {XRInput, headingFromForward} from './xr_input.js';
import {XRPhysicsHands, addXRHandsXML} from './xr_physics_hands.js';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {STLLoader} from 'three/addons/loaders/STLLoader.js';
import GUI from 'lil-gui';
import * as ort from 'onnxruntime-web';
import loadMujoco from '@mujoco/mujoco';
import {PolicyRouter} from './web_runtime.js';
import {loadFurnitureAssets, combineWithFurnitureXML, FurnitureScene} from './furniture_assets.js';
import {FurnitureController} from './furniture_controller.js';
import {VRDirectGrab} from './vr_direct_grab.js';
import {HMDTargetController,SafeTargetPlanner} from './target_navigation.js';
import {OfflineFurnitureDemo,demoBasicTargetDirection} from './offline_demo.js';
import {followCameraRoot} from './camera_follow.js';
import {StallNoiseFallback} from './recovery_stall_noise.js';

let mujoco, model, data, humanoidData = {}, policyMetadata={}, onnxSessions={};
// Baseline OU action noise. This remains adjustable in the existing GUI.
const policyRouter=new PolicyRouter({action_noise_std:.01});
// Recovery and Furniture EXIT only: after a stall, gradually increase OU
// action noise from the GUI baseline (.01 by default) to at most .08.
// Noise returns to baseline when the root moves/rotates, or the mode ends.
const stallNoiseFallback=new StallNoiseFallback({
  stallMs:2000, furnitureExitStallMs:1000, rampMs:5000, cooldownMs:2000,
  positionM:.07, rotationDeg:20, escapePositionM:.12, escapeRotationDeg:30,
  maxStd:.08
});
let xrInput, xrHands, xrOrigin;
const xrSettings={moveSpeed:1.0,framebufferScale:.75};
const xrStatus={session:"desktop",tracking:false};
let xrRequested=false,xrLive=false,desktopCamera=null,simBusy=false;
let latestXR=null,resetRequested=false;
const xrHandVisuals=new Map(),xrRayVisuals=new Map();
let furnitureScene=null, furnitureController=null, furnitureAssets=new Map(), furnitureVisual=[];
let offlineDemo=null;
const hmdTarget=new HMDTargetController();
let safePlanner=null;let safeTargetXY={x:0,y:0};
let safePlannerSuspended=false;
const safeNavInfo={mode:'DIRECT',obstacles:0,clearance:.20,searchRadius:1.20,directRadius:2.00,
  safeX:0,safeY:0};
// Read-only approach diagnostics. The coordinates are sourced from the same
// walking observation override as the neural policy, not a separate estimator.
const approachDisplay={phase:'idle',atom:'none',basicX:0,basicY:0,basicDistance:'-',
  nearestDistance:'-',turnError:'-',turnThreshold:40,gateThreshold:.30,
  policyTargetX:'-',policyTargetY:'-',localX:'-',localY:'-',facingX:'-',facingY:'-',
  policyOverride:'no'};
const approachVisual={show:true};
let headBodyId=-1;
const vrState={last:null,received:-Infinity,player:null,targetFrozen:false,followHMD:true,forwardPoint:null,
  initialTargetLocked:false,hmdQuat:null,leftPressed:false,rightPressed:false,leftLast:0,rightLast:0,doubles:0};
const furnitureStatus={registered:0,active:'none'};
const CONTACT_BODY_MAP={0:0,1:15,2:16,3:30,4:23,5:12,6:6,7:27,8:20,9:10,10:4,11:26,12:19,13:9,14:3};
// Direct grab is independent of the new physical palm contacts.
const grab = new VRDirectGrab({kp:600,kd:30,radius:.30,maxForce:500,timeoutMs:150});
let frameCount=0, running=false, lastFpsTime=0, simulationSeconds=0;
let lastObsDiagnostics=null;
let targetXY={x:0,y:0};
let playerDirection={angleDeg:0,distance:1,localX:0,localY:0};
let debugTune={actionScale:1,actionRate:0,smoothingMs:0,policySteps:8,kp:1,kd:1,force:1,inferenceMs:0,
  policyHz:30,realPolicyHz:0,actionDelta:0,clipCount:0,targetError:0,rootZ:0,rootSpeed:0};
let commandedAction=null,drivenAction=null,currentAction=null;
let policyEnabled=true,drivesEnabled=true,gravityEnabled=true,timeScale=.5;
const SIM_HZ=240, DT=1/SIM_HZ;
// Arm damping multiplier (both sides: shoulders, elbows, wrists; 14 joints total).
// Edit this value only to tune the arm Kd; 1.0 preserves the learned Newton settings.
// This is multiplied by the existing GUI global `Kd x` factor.
const ARM_KD_SCALE = 1.5;
const ARM_JOINT_RE = /^(?:left|right)_(?:shoulder|elbow|wrist)_/;
let dofMap=[], bodyMap=[], pdParams=[], servoMap=[], jointGeomMeshes=[];
let renderer,scene,camera,controls,worldGroup,gui;
// Independent of VR/HMD tracking and of the Offline Demo state.
// Follow the simulated agent by default; users can disable it in the Camera GUI.
const cameraFollow={enabled:true,smoothTime:.20,heightOffset:.05};
let lastCameraFrameMs=0;
let visualMeshGroups=[], collisionMeshGroups=[], visualMeshStatus={loaded:0,total:0,ready:false};
let visualSettings={showSTL:true,showColliders:false};
function setStatus(s){document.getElementById('loading').textContent=s;}

function _normalize(v) {
    const n = Math.sqrt(v.reduce((s, x) => s + x * x, 0));
    return n < 1e-12 ? v : v.map(x => x / n);
}

function _cross(a, b) {
    return [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]];
}

function _dot(a, b) { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]; }

function _getRotationQuat(from, to) {
    const u = _normalize(from), v = _normalize(to);
    const d = _dot(u, v);
    if (d > 1 - 1e-6) return [0, 0, 0, 1]; // identity xyzw
    if (d < 1e-6 - 1) {
        let axis = _cross([1,0,0], u);
        if (_dot(axis, axis) < 1e-6) axis = _cross([0,1,0], u);
        axis = _normalize(axis);
        return [axis[0], axis[1], axis[2], 0]; // 180 deg
    }
    const c = _cross(u, v);
    const s = Math.sqrt((1 + d) * 2), inv = 1 / s;
    const q = [c[0]*inv, c[1]*inv, c[2]*inv, 0.5*s];
    const qn = Math.sqrt(q.reduce((s, x) => s + x * x, 0));
    return q.map(x => x / qn);
}

function _quatRotate(q, v) {
    const qv = [q[0],q[1],q[2]], qw = q[3];
    const t = [2*(qv[1]*v[2]-qv[2]*v[1]), 2*(qv[2]*v[0]-qv[0]*v[2]), 2*(qv[0]*v[1]-qv[1]*v[0])];
    return [v[0]+qw*t[0]+qv[1]*t[2]-qv[2]*t[1],
            v[1]+qw*t[1]+qv[2]*t[0]-qv[0]*t[2],
            v[2]+qw*t[2]+qv[0]*t[1]-qv[1]*t[0]];
}

function _mat33ToQuat(cols) {
    const [m00,m10,m20] = cols[0], [m01,m11,m21] = cols[1], [m02,m12,m22] = cols[2];
    const tr = m00 + m11 + m22;
    let x, y, z, w;
    if (tr >= 0) {
        const h = Math.sqrt(tr + 1); w = 0.5*h; const f = 0.5/h;
        x = (m21-m12)*f; y = (m02-m20)*f; z = (m10-m01)*f;
    } else {
        let i = 0;
        if (m11 > m00) i = 1;
        if (m22 > [m00,m11,m22][i]) i = 2;
        if (i === 0) {
            const h = Math.sqrt(m00-m11-m22+1); x = 0.5*h; const f = 0.5/h;
            y = (m01+m10)*f; z = (m20+m02)*f; w = (m21-m12)*f;
        } else if (i === 1) {
            const h = Math.sqrt(m11-m22-m00+1); y = 0.5*h; const f = 0.5/h;
            z = (m12+m21)*f; x = (m01+m10)*f; w = (m02-m20)*f;
        } else {
            const h = Math.sqrt(m22-m00-m11+1); z = 0.5*h; const f = 0.5/h;
            x = (m20+m02)*f; y = (m12+m21)*f; w = (m10-m01)*f;
        }
    }
    const q = [x,y,z,w], n = Math.sqrt(q.reduce((s,v)=>s+v*v,0));
    return q.map(v => v/n);
}

function _computeJointFrame(jointAxes) {
    const axisMap = [0, 1, 2];
    const n = jointAxes.length;
    if (n === 0) return { q: [0,0,0,1], axisMap };
    if (n === 1) return { q: _getRotationQuat([1,0,0], jointAxes[0]), axisMap };

    const Q = _getRotationQuat(jointAxes[0], [1,0,0]);
    const b = _normalize(_quatRotate(Q, jointAxes[1]));

    if (n === 2) {
        if (Math.abs(_dot(b,[0,1,0])) > Math.abs(_dot(b,[0,0,1]))) {
            axisMap[1] = 1;
            const c = _normalize(_cross(jointAxes[0], jointAxes[1]));
            return { q: _mat33ToQuat([_normalize(jointAxes[0]), _normalize(jointAxes[1]), c]), axisMap };
        } else {
            axisMap[1] = 2; axisMap[2] = 1;
            const c = _normalize(_cross(jointAxes[1], jointAxes[0]));
            return { q: _mat33ToQuat([_normalize(jointAxes[0]), c, _normalize(jointAxes[1])]), axisMap };
        }
    }
    // n === 3
    if (Math.abs(_dot(b,[0,1,0])) > Math.abs(_dot(b,[0,0,1]))) {
        axisMap[1] = 1; axisMap[2] = 2;
        return { q: _mat33ToQuat([_normalize(jointAxes[0]), _normalize(jointAxes[1]), _normalize(jointAxes[2])]), axisMap };
    } else {
        axisMap[1] = 2; axisMap[2] = 1;
        return { q: _mat33ToQuat([_normalize(jointAxes[0]), _normalize(jointAxes[2]), _normalize(jointAxes[1])]), axisMap };
    }
}

// ── MJCF Parser ─────────────────────────────────────────────────────────────

function _parseVec(s, n) {
    if (!s) return null;
    const parts = s.trim().split(/\s+/).map(Number);
    return n ? parts.slice(0, n) : parts;
}

function parseMJCF(xmlText, opts = {}) {
    const parser = new DOMParser();
    const doc = parser.parseFromString(xmlText, 'text/xml');
    const root = doc.documentElement;

    let fixedBodies = opts.fixedBodies;
    if (!fixedBodies) {
        fixedBodies = new Set();
        const scan = (el, isRoot) => {
            if (!isRoot) {
                const hinges = [...el.querySelectorAll(':scope > joint')].filter(
                    j => (j.getAttribute('type') || 'hinge') !== 'free');
                const freeJ = el.querySelector(':scope > freejoint');
                if (!hinges.length && !freeJ) fixedBodies.add(el.getAttribute('name'));
            }
            for (const child of el.querySelectorAll(':scope > body')) scan(child, false);
        };
        for (const b of root.querySelector('worldbody').querySelectorAll(':scope > body'))
            scan(b, true);
    }

    const actuatorMap = {};
    const actuatorOrder = [];
    const actuatorSec = root.querySelector('actuator');
    if (actuatorSec) {
        for (const mot of actuatorSec.querySelectorAll('motor')) {
            const jname = mot.getAttribute('joint');
            if (!jname) continue;
            const gear = parseFloat(mot.getAttribute('gear') || '1');
            const frc = _parseVec(mot.getAttribute('actuatorfrcrange'), 2);
            const maxForce = frc ? Math.max(Math.abs(frc[0]), Math.abs(frc[1])) : gear;
            actuatorMap[jname] = { gear, maxForce };
            actuatorOrder.push(jname);
        }
    }

    const bodies = [], joints = [], fixedJoints = [];

    function processBody(el, parentName, parentWorldPos) {
        const name = el.getAttribute('name');
        const localPos = _parseVec(el.getAttribute('pos'), 3) || [0,0,0];
        const worldPos = localPos.map((v, i) => parentWorldPos[i] + v);

        const geoms = [];
        for (const ge of el.querySelectorAll(':scope > geom')) {
            const g = { name: ge.getAttribute('name') || name, type: ge.getAttribute('type') || 'sphere' };
            g.pos = _parseVec(ge.getAttribute('pos'), 3) || [0,0,0];
            if (ge.getAttribute('size')) g.size = _parseVec(ge.getAttribute('size'));
            if (g.type === 'sphere') g.radius = g.size[0];
            else if (g.type === 'capsule') {
                g.radius = g.size[0];
                if (ge.getAttribute('fromto')) g.fromto = _parseVec(ge.getAttribute('fromto'), 6);
            } else if (g.type === 'box') {
                g.halfExtents = g.size.slice(0, 3);
            } else if (g.type === 'cylinder') {
                g.radius = g.size[0];
                if (g.size.length > 1) g.halfHeight = g.size[1];
                if (ge.getAttribute('fromto')) {
                    g.fromto = _parseVec(ge.getAttribute('fromto'), 6);
                    const ft = g.fromto;
                    g.halfHeight = Math.sqrt((ft[3]-ft[0])**2+(ft[4]-ft[1])**2+(ft[5]-ft[2])**2) / 2;
                }
                if (!g.halfHeight) g.halfHeight = 0.1;
            }
            g.density = parseFloat(ge.getAttribute('density') || '1000');
            geoms.push(g);
        }

        const PI = Math.PI;

        function geomMassAndCenter(g) {
            let volume = 0, center = g.pos.slice();
            if (g.type === 'sphere') {
                volume = (4/3) * PI * g.radius ** 3;
            } else if (g.type === 'capsule' && g.fromto) {
                const ft = g.fromto, r = g.radius;
                const halfH = Math.sqrt((ft[3]-ft[0])**2+(ft[4]-ft[1])**2+(ft[5]-ft[2])**2) / 2;
                volume = PI * r*r * (2*halfH) + (4/3) * PI * r**3;
                center = [(ft[0]+ft[3])/2, (ft[1]+ft[4])/2, (ft[2]+ft[5])/2];
            } else if (g.type === 'capsule') {
                const r = g.radius, hh = g.size.length > 1 ? g.size[1] : 0.1;
                volume = PI * r*r * (2*hh) + (4/3) * PI * r**3;
            } else if (g.type === 'box') {
                const he = g.halfExtents || g.size.slice(0,3);
                volume = 8 * he[0] * he[1] * he[2];
            } else if (g.type === 'cylinder') {
                const r = g.radius, hh = g.halfHeight || 0.1;
                volume = PI * r*r * (2*hh);
                if (g.fromto) {
                    const ft = g.fromto;
                    center = [(ft[0]+ft[3])/2, (ft[1]+ft[4])/2, (ft[2]+ft[5])/2];
                }
            }
            return { mass: volume * g.density, center, volume };
        }

        function capsuleInertia(g) {
            const ft = g.fromto, r = g.radius;
            const dx = ft[3]-ft[0], dy = ft[4]-ft[1], dz = ft[5]-ft[2];
            const L = Math.sqrt(dx*dx+dy*dy+dz*dz);
            const halfH = L / 2;
            const cylVol = PI * r*r * L;
            const cylM = cylVol * g.density;
            const sphVol = (4/3) * PI * r**3;
            const sphM = sphVol * g.density;
            const cylIaxial = cylM * r*r / 2;
            const cylIperp = cylM * (3*r*r + L*L) / 12;
            const sphIaxial = 2 * sphM * r*r / 5;
            const sphIperp = sphIaxial + sphM * (3*r/8 + halfH)**2;
            const Iaxial = cylIaxial + sphIaxial;
            const Iperp = cylIperp + sphIperp;
            if (L < 1e-10) return [Iperp, Iperp, Iperp];
            const ax = [dx/L, dy/L, dz/L];
            return [
                Iperp + (Iaxial - Iperp) * ax[0]*ax[0],
                Iperp + (Iaxial - Iperp) * ax[1]*ax[1],
                Iperp + (Iaxial - Iperp) * ax[2]*ax[2],
            ];
        }

        let totalMass = 0;
        let com = [0, 0, 0];
        const geomData = geoms.map(g => {
            const { mass, center } = geomMassAndCenter(g);
            return { g, mass, center };
        });
        for (const { mass, center } of geomData) {
            com[0] += mass * center[0];
            com[1] += mass * center[1];
            com[2] += mass * center[2];
            totalMass += mass;
        }
        if (totalMass > 0) com = com.map(c => c / totalMass);

        let inertia = [0, 0, 0];
        for (const { g, mass, center } of geomData) {
            let Ii;
            if (g.type === 'sphere') {
                const I = (2/5) * mass * g.radius**2;
                Ii = [I, I, I];
            } else if (g.type === 'capsule' && g.fromto) {
                Ii = capsuleInertia(g);
            } else if (g.type === 'box') {
                const he = g.halfExtents || g.size.slice(0,3);
                const a=2*he[0], b=2*he[1], c=2*he[2];
                Ii = [mass*(b*b+c*c)/12, mass*(a*a+c*c)/12, mass*(a*a+b*b)/12];
            } else if (g.type === 'cylinder') {
                const r = g.radius, hh = g.halfHeight || 0.015;
                const Iaxial = mass * r*r / 2;
                const Iperp = mass * (3*r*r + (2*hh)**2) / 12;
                if (g.fromto) {
                    const ft = g.fromto, L = 2*hh;
                    const ddx = ft[3]-ft[0], ddy = ft[4]-ft[1], ddz = ft[5]-ft[2];
                    if (L > 1e-10) {
                        const ax = [ddx/L, ddy/L, ddz/L];
                        Ii = [Iperp + (Iaxial-Iperp)*ax[0]*ax[0],
                              Iperp + (Iaxial-Iperp)*ax[1]*ax[1],
                              Iperp + (Iaxial-Iperp)*ax[2]*ax[2]];
                    } else { Ii = [Iperp, Iperp, Iaxial]; }
                } else { Ii = [Iperp, Iperp, Iaxial]; }
            } else {
                Ii = [0, 0, 0];
            }
            const dx = center[0]-com[0], dy = center[1]-com[1], dz = center[2]-com[2];
            inertia[0] += Ii[0] + mass*(dy*dy+dz*dz);
            inertia[1] += Ii[1] + mass*(dx*dx+dz*dz);
            inertia[2] += Ii[2] + mass*(dx*dx+dy*dy);
        }

        // Prefer the exact MJCF inertial properties over geometry-derived estimates.
        // MJCF <inertial quat> is wxyz and defines the principal-inertia frame
        // relative to the body frame. PhysX PxTransform/PxQuat uses xyzw.
        const inertialEl = el.querySelector(':scope > inertial');
        let inertialQuat = [0, 0, 0, 1]; // xyzw
        let hasExplicitInertial = false;
        if (inertialEl) {
            const specifiedMass = Number(inertialEl.getAttribute('mass'));
            const specifiedCom = _parseVec(inertialEl.getAttribute('pos'), 3) || [0, 0, 0];
            const diagInertia = _parseVec(inertialEl.getAttribute('diaginertia'), 3);
            const quatWxyz = _parseVec(inertialEl.getAttribute('quat'), 4) || [1, 0, 0, 0];
            if (!Number.isFinite(specifiedMass) || specifiedMass <= 0 ||
                !diagInertia || diagInertia.length !== 3 ||
                !diagInertia.every(v => Number.isFinite(v) && v > 0) ||
                !specifiedCom.every(Number.isFinite) || !quatWxyz.every(Number.isFinite)) {
                throw new Error('Invalid MJCF <inertial> parameters for body ' + name);
            }
            const qlen = Math.hypot(...quatWxyz);
            if (qlen < 1e-12) throw new Error('Invalid MJCF inertial quaternion for body ' + name);
            totalMass = specifiedMass;
            com = specifiedCom;
            inertia = diagInertia;
            inertialQuat = [quatWxyz[1]/qlen, quatWxyz[2]/qlen,
                            quatWxyz[3]/qlen, quatWxyz[0]/qlen];
            hasExplicitInertial = true;
        }

        const bodyQuat = _parseVec(el.getAttribute('quat'), 4);
        const bodyLocalRot = bodyQuat ? [bodyQuat[1], bodyQuat[2], bodyQuat[3], bodyQuat[0]] : [0,0,0,1];
        bodies.push({ name, parent: parentName, pos: worldPos, localPos, localRot: bodyLocalRot, geoms,
                       mass: totalMass, inertia, com, inertialQuat, hasExplicitInertial });

        const jointEls = [...el.querySelectorAll(':scope > joint')].filter(
            j => (j.getAttribute('type') || 'hinge') !== 'free' && j.tagName !== 'freejoint');

        if (fixedBodies.has(name)) {
            fixedJoints.push({ name: name+'_fixed', parent_body: parentName, child_body: name, localPos0: localPos });
        } else if (jointEls.length && parentName !== null) {
            const axesData = [], jointAxes = [];
            for (const je of jointEls) {
                const axis = _parseVec(je.getAttribute('axis') || '1 0 0', 3);
                jointAxes.push(axis);
                const rng = _parseVec(je.getAttribute('range') || '-3.14159 3.14159', 2);
                const jname = je.getAttribute('name');
                const act = actuatorMap[jname] || { gear: 100, maxForce: 100 };
                axesData.push({
                    name: jname, mjcf_axis: axis,
                    stiffness: parseFloat(je.getAttribute('stiffness') || '0'),
                    damping: parseFloat(je.getAttribute('damping') || '0'),
                    maxForce: act.maxForce,
                    range: rng,
                    armature: parseFloat(je.getAttribute('armature') || '0'),
                });
            }

            const { q, axisMap } = _computeJointFrame(jointAxes);
            const localRot = [q[3], q[0], q[1], q[2]];

            joints.push({
                name: jointEls.length > 1 ? jointEls[0].getAttribute('name').replace(/_[^_]+$/, '') : jointEls[0].getAttribute('name'),
                parent_body: parentName, child_body: name,
                axes: axesData,
                axisMap: axisMap.slice(0, jointEls.length),
                localPos0: localPos,
                localRot,
                jointType: jointEls.length > 1 ? 'spherical' : 'revolute',
            });
        }

        for (const child of el.querySelectorAll(':scope > body'))
            processBody(child, name, worldPos);
    }

    const worldbody = root.querySelector('worldbody');
    const pelvis = worldbody.querySelector(':scope > body');
    const pelvisPos = _parseVec(pelvis.getAttribute('pos'), 3) || [0,0,0];
    processBody(pelvis, null, [0,0,0]);

    const dofInfo = [];
    for (const actName of actuatorOrder) {
        for (const jdata of joints) {
            for (let ai = 0; ai < jdata.axes.length; ai++) {
                if (jdata.axes[ai].name === actName) {
                    dofInfo.push({
                        joint_name: jdata.name, axis_name: actName,
                        physx_axis: jdata.axisMap[ai], child_body: jdata.child_body,
                    });
                    break;
                }
            }
        }
    }

    const bodyNames = bodies.map(b => b.name);
    const fk_parent_indices = bodies.map(b => b.parent === null ? -1 : bodyNames.indexOf(b.parent));
    const fk_local_translations = bodies.map(b => b.localPos);
    // MJCF body quaternions are wxyz; kinematic solver expects xyzw.
    const fk_local_rotations = bodies.map(b => b.localRot || [0, 0, 0, 1]);

    const kinematicJoints = [];
    let dofIdx = 0;
    for (let bi = 1; bi < bodies.length; bi++) {
        const bname = bodies[bi].name;
        const jdata = joints.find(j => j.child_body === bname);
        const fjdata = fixedJoints.find(j => j.child_body === bname);
        if (jdata) {
            const nDofs = jdata.axes.length;
            kinematicJoints.push({
                name: jdata.name, child_body: bname,
                type: nDofs > 1 ? 'SPHERICAL' : 'HINGE',
                dof_idx: dofIdx, dof_dim: nDofs,
                axis: nDofs === 1 ? jdata.axes[0].mjcf_axis : undefined,
            });
            dofIdx += nDofs;
        } else if (fjdata) {
            kinematicJoints.push({ name: fjdata.name, child_body: bname, type: 'FIXED', dof_idx: dofIdx, dof_dim: 0 });
        } else {
            kinematicJoints.push({ name: bname, child_body: bname, type: 'FIXED', dof_idx: dofIdx, dof_dim: 0 });
        }
    }

    return {
        bodies, joints, fixedJoints, actuatorOrder, dofInfo,
        fk_parent_indices, fk_local_translations, fk_local_rotations,
        kinematicJoints,
        act_dim: actuatorOrder.length,
    };
}

function extractOnnxMetadata(buffer) {
    const bytes = new Uint8Array(buffer);
    // Search for the sentinel key as UTF-8 bytes
    const sentinel = 'mimickit_config';
    const sentinelBytes = new TextEncoder().encode(sentinel);

    for (let i = 0; i < bytes.length - sentinelBytes.length - 10; i++) {
        let match = true;
        for (let j = 0; j < sentinelBytes.length; j++) {
            if (bytes[i + j] !== sentinelBytes[j]) { match = false; break; }
        }
        if (!match) continue;

        // Found the key. In protobuf, StringStringEntryProto has:
        //   field 1 (key): tag=0x0a, then varint length, then string
        //   field 2 (value): tag=0x12, then varint length, then string
        // Search forward from the key for the value field tag (0x12)
        const searchStart = i + sentinelBytes.length;
        for (let k = searchStart; k < Math.min(searchStart + 20, bytes.length); k++) {
            if (bytes[k] === 0x12) {
                // Read varint length
                let len = 0, shift = 0, pos = k + 1;
                while (pos < bytes.length) {
                    const b = bytes[pos++];
                    len |= (b & 0x7f) << shift;
                    shift += 7;
                    if ((b & 0x80) === 0) break;
                }
                // Extract the JSON string
                if (len > 0 && pos + len <= bytes.length) {
                    const jsonStr = new TextDecoder().decode(bytes.slice(pos, pos + len));
                    try {
                        const config = JSON.parse(jsonStr);
                        console.log('Extracted ONNX metadata (' + Object.keys(config).length + ' keys, ' +
                            Math.round(len/1024) + 'KB)');
                        return config;
                    } catch(e) {
                        console.log('Found sentinel but JSON parse failed:', e.message);
                    }
                }
                break;
            }
        }
    }
    console.log('No mimickit_config found in ONNX binary');
    return null;
}


function quatRotateVec(q, v) {
    const [qx, qy, qz, qw] = q;
    const [vx, vy, vz] = v;
    // t = 2 * cross(q_xyz, v)
    const tx = 2 * (qy*vz - qz*vy);
    const ty = 2 * (qz*vx - qx*vz);
    const tz = 2 * (qx*vy - qy*vx);
    return [
        vx + qw*tx + (qy*tz - qz*ty),
        vy + qw*ty + (qz*tx - qx*tz),
        vz + qw*tz + (qx*ty - qy*tx)
    ];
}

// Quaternion multiply a * b, both [x,y,z,w]
function quatMul(a, b) {
    const [ax,ay,az,aw] = a, [bx,by,bz,bw] = b;
    return [
        aw*bx + ax*bw + ay*bz - az*by,
        aw*by - ax*bz + ay*bw + az*bx,
        aw*bz + ax*by - ay*bx + az*bw,
        aw*bw - ax*bx - ay*by - az*bz
    ];
}

// Normalize quaternion
function quatNorm(q) {
    const [x,y,z,w] = q;
    const len = Math.sqrt(x*x + y*y + z*z + w*w) || 1;
    return [x/len, y/len, z/len, w/len];
}

// Axis-angle to quaternion [x,y,z,w] (matches torch_util.axis_angle_to_quat)
function axisAngleToQuat(axis, angle) {
    const ha = angle * 0.5;
    const s = Math.sin(ha), c = Math.cos(ha);
    const len = Math.sqrt(axis[0]*axis[0] + axis[1]*axis[1] + axis[2]*axis[2]) || 1;
    return quatNorm([axis[0]/len*s, axis[1]/len*s, axis[2]/len*s, c]);
}

// Exponential map (3D) to quaternion [x,y,z,w] (matches torch_util.exp_map_to_quat)
function expMapToQuat(ex, ey, ez) {
    const angle = Math.sqrt(ex*ex + ey*ey + ez*ez);
    if (angle < 1e-5) return [0, 0, 0, 1];
    return axisAngleToQuat([ex/angle, ey/angle, ez/angle], angle);
}

// Compute heading angle from quaternion (rotation of X-axis projected to XY plane in Z-up)
// Matches torch_util.calc_heading
function calcHeading(q) {
    const rotDir = quatRotateVec(q, [1, 0, 0]);
    return Math.atan2(rotDir[1], rotDir[0]);
}

// Compute inverse heading quaternion (rotation around Z axis by -heading)
// Matches torch_util.calc_heading_quat_inv
function calcHeadingQuatInv(q) {
    const heading = calcHeading(q);
    return axisAngleToQuat([0, 0, 1], -heading);
}

// Convert quaternion to 6D tan_norm representation.
// tan = quat_rotate(q, [1,0,0])  (rotated X axis)
// norm = quat_rotate(q, [0,0,1]) (rotated Z axis)
// result = [tan(3), norm(3)] = 6 values
// Matches torch_util.quat_to_tan_norm
function quatToTanNorm(q) {
    const tan = quatRotateVec(q, [1, 0, 0]);
    const norm = quatRotateVec(q, [0, 0, 1]);
    return [tan[0], tan[1], tan[2], norm[0], norm[1], norm[2]];
}



async function verifyOrtWasmAsset() {
 // Vite returns index.html for unknown paths. That HTML begins with '<!do',
 // leading to the opaque WebAssembly 'expected magic word' error.
 const url = `${import.meta.env.BASE_URL}ort/ort-wasm-simd-threaded.wasm`;
 const resp = await fetch(url, { cache: 'no-store' });
 if (!resp.ok) throw Error(`ONNX Runtime WASM not found: ${url} (HTTP ${resp.status}). Run npm run dev again.`);
 const magic = new Uint8Array(await resp.arrayBuffer()).subarray(0, 4);
 if (magic.length !== 4 || magic[0] !== 0 || magic[1] !== 0x61 || magic[2] !== 0x73 || magic[3] !== 0x6d) {
   throw Error(`ONNX Runtime WASM URL returned HTML instead of WASM: ${url}. Run npm install and npm run dev to copy assets.`);
 }
 console.log('[ORT] Local WASM verified:', url);
 // ORT 1.21 may dynamically import the JSEP ES module despite WASM-only EP.
 // Detect an absent/HTML-fallback module before InferenceSession.create().
 const jsepUrl = `${import.meta.env.BASE_URL}ort/ort-wasm-simd-threaded.jsep.mjs`;
 const jsepResp = await fetch(jsepUrl, { cache: 'no-store' });
 if (!jsepResp.ok) throw Error(`ONNX Runtime JSEP module missing: ${jsepUrl} (HTTP ${jsepResp.status}). Restart npm run dev to copy assets.`);
 const jsepHead = (await jsepResp.text()).slice(0, 256).trimStart();
 if (/^(?:<!doctype|<html)/i.test(jsepHead)) throw Error(`ONNX Runtime JSEP URL returned HTML: ${jsepUrl}`);
 console.log('[ORT] Local JSEP module verified:', jsepUrl);
}

async function loadOnnxModel() {
 setStatus('Loading walking / recovery / furniture ONNX ...');
 // Keep the .mjs and .wasm assets from the exact same npm package build.
 ort.env.wasm.numThreads=1;
 ort.env.wasm.wasmPaths=`${import.meta.env.BASE_URL}ort/`;
 await verifyOrtWasmAsset();
 const entries=[['walking','location.onnx',241],['recovery','recovery.onnx',237],['furniture','furniture.onnx',292]];
 for(const [name,file,dimension] of entries){
  const url=`${import.meta.env.BASE_URL}${file}`;
  const response=await fetch(url);
  if(!response.ok)throw Error(`${file} missing from public/ (HTTP ${response.status})`);
  const buf=await response.arrayBuffer(),meta=extractOnnxMetadata(buf);
  if(!meta?.mjcf_xml||meta.obs_dim!==dimension||meta.act_dim!==29||meta.character_obs_dim!==237)
   throw Error(`${file}: metadata mismatch; expected ${dimension}D obs -> 29D actions, char237`);
  const session=await ort.InferenceSession.create(buf,{executionProviders:['wasm']});
  if(session.inputNames.join(',')!=='obs'||!session.outputNames.includes('action'))
   throw Error(`${file}: expected input obs and output action`);
  onnxSessions[name]=session;policyMetadata[name]=meta;
  console.log(`[ONNX] ${name}: ${dimension}D -> 29D, ${Math.round(buf.byteLength/1024)}KiB`);
 }
 if(policyMetadata.walking.global_obs!==false||
   policyMetadata.furniture.heightmap_frame!=='heading_local_xy'||
   policyMetadata.furniture.heightmap_flatten_order!=='y_major_x_fastest'||
   policyMetadata.furniture.heightmap_value!=='absolute_world_z_meters')
  throw Error('ONNX observation metadata has unexpected frame or heightmap layout');
 if(JSON.stringify(policyMetadata.walking.key_body_ids)!==JSON.stringify(policyMetadata.recovery.key_body_ids)||
    JSON.stringify(policyMetadata.walking.key_body_ids)!==JSON.stringify(policyMetadata.furniture.key_body_ids))
  throw Error('ONNX key body IDs mismatch');
 humanoidData={...policyMetadata.walking,...parseMJCF(policyMetadata.walking.mjcf_xml)};
 if(humanoidData.dofInfo.length!==29||humanoidData.bodies.length!==31)
  throw Error('G1 skeleton does not contain expected 31 bodies / 29 DOFs');
 policyRouter.aStd=Array.from(policyMetadata.walking.a_std);
 for(const name of ['recovery','furniture']){
  const aStd=policyMetadata[name].a_std;
  if(aStd.length!==29||aStd.some((v,i)=>Math.abs(v-policyRouter.aStd[i])>1e-4))
   throw Error(`${name}: action scaling differs from walking`);
 }
 console.log('[ONNX] all 3 policies loaded; global_obs=false, character obs=237');
}


function mustID(kind,name){const id=mujoco.mj_name2id(model,mujoco.mjtObj[kind].value,name);if(id<0)throw Error('Missing MuJoCo '+kind+': '+name);return id;}
function getState(){
 const rootPos=Array.from(data.qpos.slice(0,3));
 const rootRot=[data.qpos[4],data.qpos[5],data.qpos[6],data.qpos[3]];
 const rootVel=Array.from(data.qvel.slice(0,3));
 // MuJoCo free-joint angular qvel is root-body-local; convert to world before heading removal.
 const rootAngVel=quatRotateVec(rootRot,Array.from(data.qvel.slice(3,6)));
 const dofPos=dofMap.map(d=>data.qpos[d.qpos]);
 const dofVel=dofMap.map(d=>data.qvel[d.qvel]);
 const jointRot=[];
 for(const j of humanoidData.kinematicJoints){
   if(j.type==='HINGE')jointRot.push(axisAngleToQuat(j.axis,dofPos[j.dof_idx]));
   else if(j.type==='SPHERICAL')jointRot.push(expMapToQuat(...dofPos.slice(j.dof_idx,j.dof_idx+3)));
   else jointRot.push([0,0,0,1]);
 }
 const keyRel=humanoidData.key_body_ids.map(i=>{
    const id=bodyMap[i];const p=data.xpos;
    return [p[3*id]-rootPos[0],p[3*id+1]-rootPos[1],p[3*id+2]-rootPos[2]];
 });
 return {rootPos,rootRot,rootVel,rootAngVel,dofPos,dofVel,jointRot,keyRel};
}

function buildObservation(mode='walking',cur=getState()) {
 const obs=[];const push=a=>{for(const v of a)obs.push(v);};
 const headingInv=calcHeadingQuatInv(cur.rootRot),heading=calcHeading(cur.rootRot);
 const localRootRot=quatMul(headingInv,cur.rootRot);
 push([cur.rootPos[2]]);
 push(quatToTanNorm(localRootRot));
 push(quatRotateVec(headingInv,cur.rootVel));
 push(quatRotateVec(headingInv,cur.rootAngVel)); // already converted from MuJoCo body-local to world
 for(const q of cur.jointRot)push(quatToTanNorm(q));
 push(cur.dofVel);
 for(const p of cur.keyRel)push(quatRotateVec(headingInv,p));
 if(obs.length!==237)throw Error(`Character observation ${obs.length} != 237`);
 if(mode==='walking'){
  const override=furnitureController?.walkingOverride;
  if(override?.localTarget && override?.localFacing){
   // Exact Newton FurnitureInference.walking_observation override: replace
   // the FINAL four raw observation components BEFORE ONNX normalization.
   // Do not route the temporary backward approach through SafeTargetPlanner.
   push([...override.localTarget,...override.localFacing]);
   playerDirection.localX=+override.localFacing[0].toFixed(4);
   playerDirection.localY=+override.localFacing[1].toFixed(4);
   lastObsDiagnostics={rootZ:cur.rootPos[2],targetLocal:override.localTarget.slice(),
     playerLocal:override.localFacing.slice(),furnitureOverride:true};
  }else{
   const target=[safeTargetXY.x,safeTargetXY.y];
   const loc=quatRotateVec(headingInv,[target[0]-cur.rootPos[0],target[1]-cur.rootPos[1],0]);
   let playerVec;
   // Demo Walking only: face the WHITE basic target, never the Player direction
   // GUI or the green navigation target. Furniture TURN/APPROACH has already
   // returned via walkingOverride above, preserving its exact Newton 4D input.
   if(offlineDemo?.active)playerVec=demoBasicTargetDirection(cur.rootPos,[targetXY.x,targetXY.y],
         [Math.cos(heading),Math.sin(heading)]);
   else if(vrState.forwardPoint)playerVec=[vrState.forwardPoint[0]-cur.rootPos[0],vrState.forwardPoint[1]-cur.rootPos[1]];
   else if(vrState.player&&performance.now()-vrState.received<3000)playerVec=[vrState.player[0]-cur.rootPos[0],vrState.player[1]-cur.rootPos[1]];
   else {const a=playerDirection.angleDeg*Math.PI/180;playerVec=[playerDirection.distance*Math.cos(a),playerDirection.distance*Math.sin(a)];}
   const lp=quatRotateVec(headingInv,[playerVec[0],playerVec[1],0]);const dn=Math.max(Math.hypot(lp[0],lp[1]),1e-6);
   const xy=[lp[0]/dn,lp[1]/dn];push([loc[0],loc[1],...xy]);
   playerDirection.localX=+xy[0].toFixed(4);playerDirection.localY=+xy[1].toFixed(4);
   lastObsDiagnostics={rootZ:cur.rootPos[2],targetLocal:loc.slice(0,2),playerLocal:xy,furnitureOverride:false};
  }
 }else if(mode==='furniture'){
  const pair=furnitureController?.worldPair();
  if(!pair)throw Error('Furniture policy selected without valid root/head pair');
  const h=headBodyId;
  const headPos=[data.xpos[3*h],data.xpos[3*h+1],data.xpos[3*h+2]];
  push(quatRotateVec(headingInv,pair[0].map((v,i)=>v-cur.rootPos[i])));
  push(quatRotateVec(headingInv,pair[1].map((v,i)=>v-headPos[i])));
  push(furnitureScene.sampleHeightmap(furnitureController.id,cur.rootPos,heading,
     policyMetadata.furniture.furniture_obs_radius??.75,policyMetadata.furniture.furniture_obs_grid_size??7));
 }
 const expected=policyMetadata[mode].obs_dim;
 if(obs.length!==expected)throw Error(`${mode} observation mismatch ${obs.length} != ${expected}`);
 if(!obs.every(Number.isFinite))throw Error(`Nonfinite ${mode} observation`);
 if(frameCount%15===0)document.getElementById('obsInfo').textContent=`Policy ${mode} · Obs ${obs.length}/29 · ${furnitureController?.status()??'none'}`;
 return new Float32Array(obs);
}
async function runPolicy(mode,obs){
 const tensor=new ort.Tensor('float32',obs,[1,policyMetadata[mode].obs_dim]);
 const result=await onnxSessions[mode].run({obs:tensor});
 const a=result.action.data;
 if(a.length!==29||!Array.from(a).every(Number.isFinite))throw Error(`${mode}: invalid action`);
 return policyRouter.applyOu(a,stallNoiseFallback.effectiveStd(policyRouter.noiseStd));
}
// Clear transient inputs when switching between demo and interactive sessions.
function resetTrackingAtDemoBoundary(started,root){
 // Avoid using tracking samples/forces from a previous session, and make a
 // neutral live walking goal until fresh tracking data is received.
 vrState.player=null;vrState.hmdQuat=null;vrState.forwardPoint=null;
 vrState.last=null;vrState.received=-Infinity;
 vrState.initialTargetLocked=false;vrState.targetFrozen=false;
 vrState.leftPressed=false;vrState.rightPressed=false;vrState.leftLast=0;vrState.rightLast=0;
 consumedXR=null;xrHands?.reset();
 grab.reset();hmdTarget.reset();safePlanner?.reset();
 if(!started){targetXY.x=root[0]+.5;targetXY.y=root[1];}
}
function updateHMDTarget(cur){
 // The offline demo owns the white/basic target; ignore stale XR tracking.
 if(offlineDemo?.active)return;
 if(!vrState.followHMD||!vrState.player||!vrState.hmdQuat||performance.now()-vrState.received>3000){
   hmdTarget.reset();return;
 }
 const now=performance.now();
 const dt=hmdTarget.lastAt?Math.min(.25,Math.max(1/120,(now-hmdTarget.lastAt)/1000)):1/30;
 const nominal=hmdTarget.update(vrState.player,vrState.hmdQuat,cur.rootPos,vrState.targetFrozen,dt);
 if(!vrState.targetFrozen)hmdTarget.lastAt=now;
 if(nominal){
  // Newton: the basic (white) target also avoids registered furniture and
  // the HMD-local rear semicircle before the green safe target is planned.
  const xy=safePlanner?.adjustBasicTarget(vrState.player,cur.rootPos,nominal,
      hmdTarget.placementFacing,vrState.hmdQuat,hmdTarget.moving)??nominal;
  targetXY.x=xy[0];targetXY.y=xy[1];
 }
}
function updateSafeTarget(cur){
 // The Furniture TURN/APPROACH override bypasses navigation as in Newton:
 // its raw 4D command must never be modified by the safe planner.
 const forced=furnitureController?.walkingOverride;
 if(forced?.localTarget){
  if(!safePlannerSuspended){safePlanner?.reset();safePlannerSuspended=true;}
  safeTargetXY.x=forced.target[0];safeTargetXY.y=forced.target[1];
  safeNavInfo.mode='FURNITURE OVERRIDE';
  safeNavInfo.safeX=safeTargetXY.x;safeNavInfo.safeY=safeTargetXY.y;
  return;
 }
 if(safePlannerSuspended){safePlanner?.reset();safePlannerSuspended=false;}
 const desired=[targetXY.x,targetXY.y];
 const p=(vrState.player&&performance.now()-vrState.received<3000)?vrState.player:null;
 const liveHMD=!vrState.targetFrozen&&vrState.followHMD;
 const xy=safePlanner?.resolve(cur.rootPos,desired,p,liveHMD,
      (liveHMD&&p)?vrState.hmdQuat:null)??desired;
 safeTargetXY.x=xy[0];safeTargetXY.y=xy[1];
 safeNavInfo.mode=safePlanner?.mode??'DIRECT';
 safeNavInfo.obstacles=safePlanner?.obstacleCount??0;
 safeNavInfo.safeX=xy[0];safeNavInfo.safeY=xy[1];
}
function invalidateXRHand(name){
 grab.invalidate(name);xrHands?.invalidate(name);
 vrState[name+'Pressed']=false;vrState[name+'Last']=0;
}
let consumedXR=null;
function handleXRTracking(sample){
 if(sample&&sample===consumedXR)return;
 consumedXR=sample;
 if(!sample){
  vrState.player=null;vrState.hmdQuat=null;vrState.received=-Infinity;
  for(const name of ['left','right'])invalidateXRHand(name);
  return;
 }
 const now=sample.at??performance.now();
 if(performance.now()-now>150){handleXRTracking(null);return;}
 vrState.received=now;vrState.player=sample.player;
 vrState.hmdQuat=headingFromForward(sample.forward,vrState.hmdQuat??undefined);
 if(!vrState.initialTargetLocked){
  vrState.initialTargetLocked=true;vrState.targetFrozen=false;
  hmdTarget.reset();
 }
 for(const name of ['left','right']){
  const pose=sample.hands[name],key=name+'Pressed',last=name+'Last';
  if(!pose){invalidateXRHand(name);continue;}
  const {pos:hand,forward,trigger:trig}=pose;
  xrHands.set(name,pose,now);
  grab.updateHand(name,trig,hand,now,data.xpos,bodyMap,CONTACT_BODY_MAP);
  if(trig<=.10)vrState[key]=false;
  else if(trig>=.25&&!vrState[key]){
   vrState[key]=true;
   if(vrState[last]&&now-vrState[last]<=650){
    vrState[last]=0;vrState.doubles++;
    if(name==='left'){
     let pointed=null;
     if(forward[2]>-.65&&Math.hypot(...forward.slice(0,2))>=.10)
      pointed=furnitureController.enterPointed(pose.rayPos??hand,forward);
     if(pointed===true){
      vrState.targetFrozen=true;
      if(furnitureController.manualTarget){targetXY.x=furnitureController.manualTarget[0];targetXY.y=furnitureController.manualTarget[1];}
     }else if(pointed!==false&&!furnitureController.requestExit(getState().rootPos,calcHeading(getState().rootRot))){
      vrState.targetFrozen=!vrState.targetFrozen;
     }
    }else{
     if(furnitureController.active)furnitureController.requestRefresh(getState().rootPos,calcHeading(getState().rootRot));
     else if(forward[2]<=-.65)vrState.forwardPoint=null;
     else {const u=Math.hypot(forward[0],forward[1]);if(u>.10)vrState.forwardPoint=[vrState.player[0]+5*forward[0]/u,vrState.player[1]+5*forward[1]/u];}
    }
   }else vrState[last]=now;
  }
 }
}
function applyContactForces(){
 data.xfrc_applied.fill(0);
 const now=performance.now();
 xrHands.apply(now);
 grab.applyForces(data.xfrc_applied,data.xpos,simulationSeconds,now);
}
// Manual furniture layout: use the existing collision-safe grid placement,
// without starting the autonomous demo's furniture-selection timer.
function placeLocalFurniture(root){
 furnitureScene.setPoses(offlineDemo.layout(root));
 offlineDemo.placed=furnitureScene.active.size;
 furnitureScene.sync();mujoco.mj_forward(model,data);
}
function applyXRSessionChange(){
 if(xrLive===xrRequested)return;
 xrLive=xrRequested;
 if(offlineDemo.active)offlineDemo.stop();
 resetTrackingAtDemoBoundary(false,getState().rootPos);
 if(!furnitureScene.active.size)placeLocalFurniture(getState().rootPos);
 if(xrLive){offlineDemo.enabled=false;furnitureController.reset();safePlanner.reset();}
 accum=0;
}

async function initMuJoCo(){
 setStatus('Initializing MuJoCo WASM ...');
 // Vite's SPA fallback returns index.html for missing .wasm URLs. Always serve
 // MuJoCo's WASM from public/ and give Emscripten an explicit locateFile path.
 const wasmURL = `${import.meta.env.BASE_URL}mujoco/mujoco.wasm`;
 const wasmResponse = await fetch(wasmURL, {cache:'no-store'});
 if (!wasmResponse.ok) throw Error(`[MuJoCo] WASM HTTP ${wasmResponse.status} at ${wasmURL}`);
 const magic = new Uint8Array(await wasmResponse.arrayBuffer()).slice(0,4);
 if (magic.length !== 4 || magic[0] !== 0 || magic[1] !== 0x61 || magic[2] !== 0x73 || magic[3] !== 0x6d) {
   throw Error(`[MuJoCo] Invalid WASM at ${wasmURL}; received ${Array.from(magic).map(x=>x.toString(16).padStart(2,'0')).join(' ')} (HTML fallback?). Run npm run dev to copy the package WASM.`);
 }
 console.log('[MuJoCo] Local WASM verified:', wasmURL);
 mujoco=await loadMujoco({locateFile: filename => filename.endsWith('.wasm') ? wasmURL : filename});
 const xmlRes=await fetch(`${import.meta.env.BASE_URL}g1_collision.xml`);if(!xmlRes.ok)throw Error('g1_collision.xml missing');
 furnitureAssets=await loadFurnitureAssets(import.meta.env.BASE_URL);
 furnitureScene=new FurnitureScene(furnitureAssets);
 safePlanner=new SafeTargetPlanner(furnitureScene);
 furnitureController=new FurnitureController(furnitureScene);
 offlineDemo=new OfflineFurnitureDemo({scene:furnitureScene,controller:furnitureController,
   onTarget:(xy,facing)=>{
     targetXY.x=xy[0];targetXY.y=xy[1];
     // Do not overwrite the manual Player direction GUI for offline demos.
     // Furniture approach facing is supplied separately by walkingOverride.
   }});
 furnitureStatus.registered=furnitureAssets.size;
 const fullXML=addXRHandsXML(combineWithFurnitureXML(await xmlRes.text(),furnitureAssets));
 model=mujoco.MjModel.from_xml_string(fullXML);
 data=new mujoco.MjData(model);
 furnitureScene.attach(model,data,mujoco);
 const gainRes=await fetch(`${import.meta.env.BASE_URL}joint_pd.json`);if(!gainRes.ok)throw Error('joint_pd.json missing');
 const gains=await gainRes.json();
 const bodyNames=humanoidData.bodies.map(b=>b.name);
 bodyMap=bodyNames.map(name=>mustID('mjOBJ_BODY',name));
 dofMap=humanoidData.dofInfo.map((d,i)=>{
  const id=mustID('mjOBJ_JOINT',d.axis_name);
  return {name:d.axis_name,joint:id,qpos:model.jnt_qposadr[id],qvel:model.jnt_dofadr[id],body:d.child_body};
 });
 if(model.nq!==50 || model.nv!==47 || dofMap.length!==29 || dofMap.some(d=>d.qpos>=36||d.qvel>=35))
  throw Error(`MuJoCo dimension mismatch nq=${model.nq}, nv=${model.nv}, G1 DOF=${dofMap.length} expected 50,47,29`);
 xrHands=new XRPhysicsHands(model,data,mujoco,bodyMap);
 if(xrHands.hands.left.qp!==36||xrHands.hands.right.qp!==43||xrHands.hands.left.qv!==35||xrHands.hands.right.qv!==41)
  throw Error("Unexpected XR hand joint order; G1 observation layout must remain unchanged");
 pdParams=dofMap.map(d=>{const p=gains[d.name];if(!p)throw Error('Missing gains for '+d.name);return p;});
 // Every original torque motor is replaced with one MuJoCo general position servo.
 if(model.nu!==29)throw Error(`Expected 29 Newton-style servos, got ${model.nu}`);
 servoMap=dofMap.map((d,i)=>{
   const id=mustID('mjOBJ_ACTUATOR',d.name+'_servo');
   return {id,name:d.name};
 });
 // Detect the expected MuJoCo parameter layout rather than silently writing to wrong offsets.
 for(const [key,expectedStride] of [['actuator_gainprm',10],['actuator_biasprm',10],['actuator_forcerange',2]]){
   if(!model[key] || model[key].length !== model.nu*expectedStride)
     throw Error(`MuJoCo JS binding mismatch: ${key}, expected ${model.nu*expectedStride}, got ${model[key]?.length}`);
 }
 console.log('[MuJoCo] Newton-style general position servos:',servoMap.length,'; no JS torque PD');
 console.log('[MuJoCo] loaded model',model.nbody,'bodies',model.nq,'nq',model.nv,'nv',model.nu,'nu');
 headBodyId=mustID('mjOBJ_BODY',policyMetadata.furniture.furniture_head_body??'head_link');
 if(policyMetadata.furniture.furniture_head_local_offset?.some(x=>Math.abs(x)>1e-8))
  console.warn('[Furniture] nonzero head offset requires separate world rotation adjustment');
 offlineDemo.enabled=false;
 resetHumanoid();
 placeLocalFurniture(getState().rootPos);
}
function resetHumanoid(){
 if(!model)return;
 mujoco.mj_resetData(model,data);
 furnitureScene?.sync();
 const p=humanoidData.init_root_pos || [0,0,.8], r=humanoidData.init_root_rot_quat||[0,0,0,1];
 data.qpos.set(p,0);data.qpos.set([r[3],r[0],r[1],r[2]],3);
 const init=humanoidData.init_dof_pos || new Array(29).fill(0);
 dofMap.forEach((d,i)=>{data.qpos[d.qpos]=init[i];data.qvel[d.qvel]=0;});
 data.qvel.fill(0);data.qfrc_applied.fill(0);
 grab.reset();consumedXR=null;xrHands?.reset();
 // Set the position references before forward dynamics (never reset controls to zero).
 for(let i=0;i<29;i++) data.ctrl[servoMap[i].id]=init[i];
 mujoco.mj_forward(model,data);
 commandedAction=Float32Array.from(init);drivenAction=Float32Array.from(init);
 currentAction=null;simulationSeconds=0;accum=0;physTick=0;resetGrace=120;
 policyRouter.reset();stallNoiseFallback.reset();furnitureController?.reset();hmdTarget.reset();
 offlineDemo?.robotReset(Array.from(data.qpos.slice(0,3)),performance.now());
 safePlanner?.reset();safePlannerSuspended=false;
 safeTargetXY.x=targetXY.x;safeTargetXY.y=targetXY.y;
 console.log('[MuJoCo] reset initial root',p,'initial dof',init);
}
function applyActions(action){
 const prev=commandedAction, init=humanoidData.init_dof_pos||new Array(29).fill(0);
 let maxDelta=0,clipped=0;const next=new Float32Array(29);
 for(let i=0;i<29;i++){
   const raw=init[i]+debugTune.actionScale*(action[i]-init[i]);
   const lo=humanoidData.action_low?.[i] ?? -Infinity;
   const hi=humanoidData.action_high?.[i] ?? Infinity;
   const a=Math.min(hi,Math.max(lo,raw));if(Math.abs(raw-a)>1e-6)clipped++;
   maxDelta=Math.max(maxDelta,Math.abs(a-(prev ? prev[i] : a)));next[i]=a;
 }
 commandedAction=next;debugTune.actionDelta=maxDelta;debugTune.clipCount=clipped;
}
// MuJoCo built-in general actuator: gainprm=[Kp], biasprm=[0,-Kp,-Kd].
// Torque = Kp*(ctrl-qpos) - Kd*qvel, clamped internally by forcerange.
// This replaces qfrc_applied PD; qfrc_applied remains zero.
function applyServoTargets(){
 let maxErr=0;
 const gainStride=model.actuator_gainprm.length/model.nu;
 const biasStride=model.actuator_biasprm.length/model.nu;
 const alpha=debugTune.smoothingMs>0?1-Math.exp(-DT/(debugTune.smoothingMs/1000)):1;
 const maxMove=debugTune.actionRate>0?debugTune.actionRate*DT:Infinity;
 data.qfrc_applied.fill(0);
 for(let i=0;i<29;i++){
   const d=dofMap[i],p=pdParams[i],act=servoMap[i].id;
   drivenAction[i]+=Math.min(maxMove,Math.max(-maxMove,(commandedAction[i]-drivenAction[i])*alpha));
   const err=drivenAction[i]-data.qpos[d.qpos];maxErr=Math.max(maxErr,Math.abs(err));
   const kp=drivesEnabled?p.kp*debugTune.kp:0;
   const kd=drivesEnabled?p.kd*debugTune.kd*(ARM_JOINT_RE.test(d.name)?ARM_KD_SCALE:1):0;
   model.actuator_gainprm[act*gainStride]=kp;
   model.actuator_biasprm[act*biasStride+1]=-kp;
   model.actuator_biasprm[act*biasStride+2]=-kd;
   const limit=p.limit*debugTune.force;
   model.actuator_forcerange[act*2]=-limit;
   model.actuator_forcerange[act*2+1]=limit;
   data.ctrl[act]=drivenAction[i];
 }
 debugTune.targetError=maxErr;
}

// The original Newton training MJCF is used only as a VISUAL manifest.
// Physics continues to load g1_collision.xml unchanged. STL vertices are
// interpreted in MJCF's Z-up body-local coordinates (the group already follows
// the corresponding MuJoCo body's xpos/xquat).
async function loadG1VisualSTLs(){
 const url=`${import.meta.env.BASE_URL}g1.xml`;
 const xmlResponse=await fetch(url);
 if(!xmlResponse.ok)throw Error(`[Visual] Cannot fetch ${url}: ${xmlResponse.status}`);
 const doc=new DOMParser().parseFromString(await xmlResponse.text(),'application/xml');
 if(doc.querySelector('parsererror')) throw Error('[Visual] g1.xml parser error');
 const assets=new Map();
 for(const m of doc.querySelectorAll('asset > mesh')){
   assets.set(m.getAttribute('name'),m.getAttribute('file'));
 }
 const groupByBody=new Map();
 for(const entry of jointGeomMeshes) {
   const name=humanoidData.bodies.find((b,i)=>bodyMap[i]===entry.id)?.name;
   if(name)groupByBody.set(name,entry.group);
 }
 const loader=new STLLoader();
 const materialCache=new Map();
 const entries=[];
 for(const body of doc.querySelectorAll('worldbody body')){
   const bodyName=body.getAttribute('name');
   const parent=groupByBody.get(bodyName);
   if(!parent)continue;
   for(const geom of body.querySelectorAll(':scope > geom[type="mesh"]')){
     const meshName=geom.getAttribute('mesh');
     if(!assets.has(meshName))throw Error(`[Visual] Missing asset declaration: ${meshName}`);
     entries.push({bodyName, parent, geom, meshName, file:assets.get(meshName)});
   }
 }
 visualMeshStatus.total=entries.length;
 const geoCache=new Map();
 const getGeometry=async(file)=>{
   if(!geoCache.has(file)){
     geoCache.set(file,(async()=>{
       const src=`${import.meta.env.BASE_URL}${file}`;
       const response=await fetch(src);
       if(!response.ok)throw Error(`[Visual] ${src} HTTP ${response.status}`);
       const geom=loader.parse(await response.arrayBuffer());
       if(!geom.attributes.normal)geom.computeVertexNormals();
       return geom;
     })());
   }
   return geoCache.get(file);
 };
 // Visual attachments are kept separate from collision meshes and use the
 // body-frame transform from MuJoCo without creating any collision geometry.
 const results=await Promise.allSettled(entries.map(async(e)=>{
   const geometry=await getGeometry(e.file);
   const rgba=(e.geom.getAttribute('rgba')||'0.7 0.7 0.7 1').trim().split(/\s+/).map(Number);
   const mk=rgba.map(v=>v.toFixed(5)).join(',');
   if(!materialCache.has(mk)){
     materialCache.set(mk,new THREE.MeshStandardMaterial({
       color:new THREE.Color(rgba[0],rgba[1],rgba[2]),
       opacity:rgba[3],transparent:rgba[3]<0.999,
       roughness:.72,metalness:.16,side:THREE.DoubleSide
     }));
   }
   const visual=new THREE.Mesh(geometry,materialCache.get(mk));
   const pos=(e.geom.getAttribute('pos')||'0 0 0').trim().split(/\s+/).map(Number);
   const q=(e.geom.getAttribute('quat')||'1 0 0 0').trim().split(/\s+/).map(Number);
   visual.position.set(pos[0],pos[1],pos[2]);
   visual.quaternion.set(q[1],q[2],q[3],q[0]);
   visual.castShadow=true;visual.receiveShadow=true;
   visual.name=`${e.bodyName}/${e.meshName}`;
   e.parent.add(visual);visualMeshGroups.push(visual);
   visualMeshStatus.loaded++;
 }));
 const failed=results.filter(r=>r.status==='rejected');
 if(failed.length)console.warn(`[Visual] ${failed.length} STL files failed; fallback colliders remain available`,failed.map(r=>r.reason));
 visualMeshStatus.ready=visualMeshStatus.loaded>0;
 visualSettings.showColliders=failed.length>0;
 refreshVisualVisibility();
 console.log(`[Visual] G1 STL loaded ${visualMeshStatus.loaded}/${visualMeshStatus.total} from training MJCF; physics unchanged`);
}
function refreshVisualVisibility(){
 for(const v of visualMeshGroups)v.visible=visualSettings.showSTL;
 for(const c of collisionMeshGroups)c.visible=visualSettings.showColliders;
}

function initThree(){
 renderer=new THREE.WebGLRenderer({antialias:true});renderer.setSize(innerWidth,innerHeight);
 renderer.setPixelRatio(Math.min(devicePixelRatio,2));renderer.shadowMap.enabled=false;
 renderer.xr.enabled=true;renderer.xr.setReferenceSpaceType("local-floor");
 renderer.xr.setFramebufferScaleFactor(xrSettings.framebufferScale);
 document.body.appendChild(renderer.domElement);
 scene=new THREE.Scene();scene.background=new THREE.Color(0x151927);
 camera=new THREE.PerspectiveCamera(48,innerWidth/innerHeight,.05,100);camera.position.set(2.5,1.7,2.4);
 xrOrigin=new THREE.Group();scene.add(xrOrigin);xrOrigin.add(camera);
 xrInput=new XRInput(xrOrigin,xrSettings);
 controls=new OrbitControls(camera,renderer.domElement);controls.target.set(0,0.85,0);controls.enableDamping=true;
 scene.add(new THREE.HemisphereLight(0xffffff,0x454060,2));
 const light=new THREE.DirectionalLight(0xffffff,2);light.position.set(3,5,4);scene.add(light);
 worldGroup=new THREE.Group();worldGroup.rotation.x=-Math.PI/2;scene.add(worldGroup);
 for(const [name,h] of Object.entries(xrHands.hands)){
  const mesh=new THREE.Mesh(new THREE.BoxGeometry(.09,.056,.13),new THREE.MeshStandardMaterial({color:name==='left'?0x42b8f5:0xf2a45b}));
  mesh.visible=false;worldGroup.add(mesh);xrHandVisuals.set(name,mesh);
  const ray=new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(),new THREE.Vector3(0,0,1)]),new THREE.LineBasicMaterial({color:name==='left'?0x42b8f5:0xf2a45b,transparent:true,opacity:.65}));
  ray.visible=false;worldGroup.add(ray);xrRayVisuals.set(name,ray);
 }
 renderer.xr.addEventListener('sessionstart',()=>{
  desktopCamera={p:camera.position.clone(),q:camera.quaternion.clone(),target:controls.target.clone()};
  const root=getState().rootPos;
  xrOrigin.position.set(root[0],0,-root[1]+2);xrOrigin.rotation.set(0,0,0);
  camera.position.set(0,0,0);camera.quaternion.identity();camera.updateMatrixWorld(true);
  controls.enabled=false;xrInput.reset();xrRequested=true;xrStatus.session='immersive-vr';
  lastStamp=0;
 });
 renderer.xr.addEventListener('sessionend',()=>{
  xrRequested=false;latestXR=null;xrStatus.session='desktop';xrStatus.tracking=false;
  xrOrigin.position.set(0,0,0);xrOrigin.rotation.set(0,0,0);xrInput.reset();
  if(desktopCamera){camera.position.copy(desktopCamera.p);camera.quaternion.copy(desktopCamera.q);controls.target.copy(desktopCamera.target);}
  controls.enabled=true;lastCameraFrameMs=0;lastStamp=0;
 });
 const floor=new THREE.Mesh(new THREE.PlaneGeometry(35,35),new THREE.MeshStandardMaterial({color:0x353a4b,roughness:1}));
 floor.receiveShadow=true;worldGroup.add(floor);
 const grid=new THREE.GridHelper(35,70,0x525d77,0x2a3040);grid.rotation.x=Math.PI/2;grid.position.z=.002;worldGroup.add(grid);
 // Only collision geoms. MuJoCo itself parses the real body rotations/positions.
 // Render each geom in its own body-local coordinate frame.
 const geomIds=new Map();
 for(let bi=0;bi<humanoidData.bodies.length;bi++){
   const b=humanoidData.bodies[bi];const mb=bodyMap[bi];
   const group=new THREE.Group();worldGroup.add(group);
   for(const g of b.geoms){
     let mesh=null;const material=new THREE.MeshStandardMaterial({color: b.name.includes('left')?0x72a4dc:b.name.includes('right')?0xa68bd6:0xa2adbf,metalness:.15,roughness:.7});
     if(g.type==='sphere'){
        mesh=new THREE.Mesh(new THREE.SphereGeometry(g.radius,14,10),material);
        mesh.position.set(...g.pos);
     }else if(g.type==='capsule' && g.fromto){
        const f=g.fromto,a=new THREE.Vector3(f[0],f[1],f[2]),z=new THREE.Vector3(f[3],f[4],f[5]),v=z.clone().sub(a);
        mesh=new THREE.Mesh(new THREE.CapsuleGeometry(g.radius,v.length(),5,10),material);
        mesh.position.copy(a.add(z).multiplyScalar(.5));mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0,1,0),v.normalize());
     }else if(g.type==='box'){
        mesh=new THREE.Mesh(new THREE.BoxGeometry(...g.halfExtents.map(x=>2*x)),material);mesh.position.set(...g.pos);
     }else if(g.type==='cylinder'){
        const hh=g.halfHeight||0.02;mesh=new THREE.Mesh(new THREE.CylinderGeometry(g.radius,g.radius,2*hh,12),material);mesh.rotation.x=Math.PI/2;
        if(g.pos)mesh.position.set(...g.pos);
     }
     if(mesh){mesh.castShadow=true;group.add(mesh);collisionMeshGroups.push(mesh);}
   }
   jointGeomMeshes.push({id:mb,group});
 }
 // Pre-registered Newton XML furniture visuals (all geometry is in the physics model).
 for(const [id,asset] of furnitureAssets){
   const bodyId=furnitureScene.mocapMap.get(id)?.bodyId;
   const group=new THREE.Group();group.name=`atom_${id}`;worldGroup.add(group);
   const mat=new THREE.MeshStandardMaterial({color:0x8bad68,roughness:.82,transparent:true,opacity:1.0});
   for(const b of asset.geoms){
     const mesh=new THREE.Mesh(new THREE.BoxGeometry(b.half[0]*2,b.half[1]*2,b.half[2]*2),mat);
     mesh.position.set(...b.pos);mesh.quaternion.set(...b.quat);mesh.receiveShadow=true;mesh.castShadow=true;group.add(mesh);
   }
   furnitureVisual.push({bodyId,group});
 }
 const rootMarker=new THREE.Mesh(new THREE.SphereGeometry(.045,12,10),new THREE.MeshBasicMaterial({color:0x418fff}));
 const headMarker=new THREE.Mesh(new THREE.SphereGeometry(.045,12,10),new THREE.MeshBasicMaterial({color:0xf15c5c}));
 rootMarker.visible=false;headMarker.visible=false;worldGroup.add(rootMarker,headMarker);
 window.__furnitureMarkers=[rootMarker,headMarker];
 // White = unmodified basic target, green = actual safe walking target.
 const marker=new THREE.Mesh(new THREE.SphereGeometry(.060,16,10),new THREE.MeshBasicMaterial({color:0xffffff}));marker.position.z=.07;worldGroup.add(marker);
 const safeMarker=new THREE.Mesh(new THREE.SphereGeometry(.055,16,10),new THREE.MeshBasicMaterial({color:0x20f04c}));safeMarker.position.z=.11;worldGroup.add(safeMarker);
 const arrow=new THREE.ArrowHelper(new THREE.Vector3(1,0,0),new THREE.Vector3(0,0,.08),.5,0x70dc9e);worldGroup.add(arrow);
 // Newton furniture entry visualization. White: frozen basic target. Green:
 // actual walking target. Amber ring: currently injected TURN/APPROACH goal.
 // Cyan arrow: the actual world-facing direction used by the walking actor.
 const approachRing=new THREE.Mesh(new THREE.TorusGeometry(.087,.012,8,24),
      new THREE.MeshBasicMaterial({color:0xffa62b,depthTest:false}));
 approachRing.position.z=.12;approachRing.renderOrder=5;worldGroup.add(approachRing);
 const approachArrow=new THREE.ArrowHelper(new THREE.Vector3(1,0,0),new THREE.Vector3(0,0,.20),.58,0x25d1ff,.15,.085);
 worldGroup.add(approachArrow);
 const aimGeometry=new THREE.BufferGeometry();
 aimGeometry.setAttribute('position',new THREE.BufferAttribute(new Float32Array(6),3));
 const aimLine=new THREE.Line(aimGeometry,new THREE.LineBasicMaterial({color:0xffa62b,transparent:true,opacity:.9}));
 worldGroup.add(aimLine);
 // The locked basic target is visible without changing the Walking policy.
 const basicArrow=new THREE.ArrowHelper(new THREE.Vector3(1,0,0),new THREE.Vector3(0,0,.17),.36,0xffffff,.10,.055);
 worldGroup.add(basicArrow);
 function syncMarkers(){
  const root=[data.qpos[0],data.qpos[1]];
  marker.position.set(targetXY.x,targetXY.y,.07);
  safeMarker.position.set(safeTargetXY.x,safeTargetXY.y,.11);
  const a=playerDirection.angleDeg*Math.PI/180;
  const defaultDir=[Math.cos(a),Math.sin(a)];
  // Show the actual demo Walking direction on the original green arrow.
  // The cyan Furniture approach arrow is independent and unchanged.
  const rootHeading=calcHeading([data.qpos[4],data.qpos[5],data.qpos[6],data.qpos[3]]);
  const basicFacing=(offlineDemo?.active && !furnitureController?.walkingOverride?.localTarget)
      ? demoBasicTargetDirection(root,[targetXY.x,targetXY.y],
          [Math.cos(rootHeading),Math.sin(rootHeading)])
      : defaultDir;
  arrow.position.set(root[0],root[1],.08);
  arrow.setDirection(new THREE.Vector3(basicFacing[0],basicFacing[1],0));
  const f=furnitureController,cmd=f?.walkingOverride,info=f?.approachInfo;
  const display=approachVisual.show&&f&&(f.stage==='pending'||f.stage==='turn'||f.stage==='approach');
  const active=display&&!!cmd?.localTarget;
  approachRing.visible=active;approachArrow.visible=active;aimLine.visible=active;
  basicArrow.visible=!!display;
  if(display){
   // Arrow from the root to the white (frozen) basic target; independent
   // of the policy's temporary Newton turn/approach observation override.
   const dx=targetXY.x-root[0],dy=targetXY.y-root[1],dl=Math.hypot(dx,dy);
   basicArrow.position.set(root[0],root[1],.17);
   basicArrow.setDirection(new THREE.Vector3(dl>1e-8?dx/dl:1,dl>1e-8?dy/dl:0,0));
   basicArrow.setLength(Math.max(.16,Math.min(dl,1.25)),.10,.055);
  }
  if(active){
   approachRing.position.set(cmd.target[0],cmd.target[1],.12);
   approachArrow.position.set(root[0],root[1],.20);
   approachArrow.setDirection(new THREE.Vector3(cmd.facing[0],cmd.facing[1],0));
   const len=Math.hypot(cmd.target[0]-root[0],cmd.target[1]-root[1]);
   approachArrow.setLength(.58,.15,.085);
   const attr=aimGeometry.attributes.position;
   attr.setXYZ(0,root[0],root[1],.12);
   attr.setXYZ(1,cmd.target[0],cmd.target[1],.12);
   attr.needsUpdate=true;
  }
  if(info){
   approachDisplay.phase=f.stage.toUpperCase();
   approachDisplay.atom=String(info.atom??'none');
   approachDisplay.basicX=targetXY.x;approachDisplay.basicY=targetXY.y;
   approachDisplay.basicDistance=info.basicDistance==null?'-':info.basicDistance.toFixed(3);
   approachDisplay.nearestDistance=info.nearestDistance==null?'-':info.nearestDistance.toFixed(3);
   approachDisplay.turnError=info.turnErrorDeg==null?'-':info.turnErrorDeg.toFixed(1);
   approachDisplay.policyOverride=active?'TURN/APPROACH raw 4D':'normal';
   approachDisplay.policyTargetX=active?cmd.target[0].toFixed(3):safeTargetXY.x.toFixed(3);
   approachDisplay.policyTargetY=active?cmd.target[1].toFixed(3):safeTargetXY.y.toFixed(3);
   approachDisplay.localX=active?cmd.localTarget[0].toFixed(3):'-';
   approachDisplay.localY=active?cmd.localTarget[1].toFixed(3):'-';
   approachDisplay.facingX=active?cmd.localFacing[0].toFixed(3):'-';
   approachDisplay.facingY=active?cmd.localFacing[1].toFixed(3):'-';
  }
 }
 window.__syncMarkers=syncMarkers;
 const resizeDesktop=()=>{
  if(renderer.xr.isPresenting || xrRequested)return;
  camera.aspect=innerWidth/innerHeight;camera.updateProjectionMatrix();renderer.setSize(innerWidth,innerHeight);
 };
 addEventListener('resize',resizeDesktop);
 renderer.xr.addEventListener('sessionend',()=>requestAnimationFrame(resizeDesktop));
}
function updateScene(){
 for(const [name,mesh] of xrHandVisuals){
  const h=xrHands.hands[name],b=h.body;mesh.visible=xrRequested&&h.active&&!!latestXR?.hands?.[name];
  const ray=xrRayVisuals.get(name),pose=latestXR?.hands?.[name];
  ray.visible=xrRequested&&!!pose;
  if(ray.visible){ray.position.fromArray(pose.rayPos??pose.pos);ray.quaternion.setFromUnitVectors(new THREE.Vector3(0,0,1),new THREE.Vector3(...pose.forward).normalize());ray.scale.z=.6;}
  if(mesh.visible){mesh.position.fromArray(data.xpos,3*b);mesh.quaternion.set(data.xquat[4*b+1],data.xquat[4*b+2],data.xquat[4*b+3],data.xquat[4*b]);}
 }
 for(const {id,group} of jointGeomMeshes){
  const pos=data.xpos,quat=data.xquat;
  group.position.set(pos[id*3],pos[id*3+1],pos[id*3+2]);
  group.quaternion.set(quat[id*4+1],quat[id*4+2],quat[id*4+3],quat[id*4]);
 }
 for(const {bodyId,group} of furnitureVisual){
  group.position.set(data.xpos[3*bodyId],data.xpos[3*bodyId+1],data.xpos[3*bodyId+2]);
  group.quaternion.set(data.xquat[4*bodyId+1],data.xquat[4*bodyId+2],data.xquat[4*bodyId+3],data.xquat[4*bodyId]);
 }
 const pair=furnitureController?.worldPair(),markers=window.__furnitureMarkers;
 if(markers){for(let i=0;i<2;i++){markers[i].visible=!!pair;if(pair)markers[i].position.set(...pair[i]);}}
 window.__syncMarkers?.();
 // Track the simulated pelvis in Three.js coordinates (MJCF XYZ -> X,Z,-Y).
 // Move both camera and OrbitControls target identically to retain user orbit/zoom.
 const frameMs=performance.now();
 const frameDT=lastCameraFrameMs>0?Math.min(.1,Math.max(0,(frameMs-lastCameraFrameMs)/1000)):1/60;
 lastCameraFrameMs=frameMs;
 if(!renderer.xr.isPresenting){followCameraRoot(camera,controls,data.qpos,cameraFollow,frameDT);controls.update();}
 renderer.render(scene,camera);
}
function initGUI(){
 gui=new GUI({title:'MimicKit / WebXR'});
 gui.close(); // Start collapsed; click the title bar to expand.
 gui.add({reset:()=>{resetRequested=true;}},'reset').name('Reset');
 // Desktop camera follow only. No HMD coupling.
 const cam=gui.addFolder('Camera');
 cam.add(cameraFollow,'enabled').name('Follow agent').onChange(()=>{lastCameraFrameMs=0;});
 cam.add(cameraFollow,'smoothTime',.03,1,.01).name('Follow smooth (s)');
 cam.add(cameraFollow,'heightOffset',-.5,1,.05).name('Target height (m)');
 const ctrl=gui.addFolder('3 Policies / WebXR');
 ctrl.add(furnitureStatus,'registered').name('Registered furniture').listen().disable();
 ctrl.add(furnitureStatus,'active').name('Furniture phase').listen().disable();
 ctrl.add(xrStatus,'session').name('XR session').listen().disable();
 ctrl.add(xrStatus,'tracking').name('Tracking').listen().disable();
 ctrl.add(xrSettings,'moveSpeed',0,2,.1).name('Move speed (m/s)');
 ctrl.add(xrSettings,'framebufferScale',.5,1,.05).name('XR render scale (next session)').onChange(v=>{if(!renderer.xr.isPresenting)renderer.xr.setFramebufferScaleFactor(v);});
 const df=gui.addFolder('Offline Demo');
 df.add(offlineDemo,'enabled').name('Auto demo (desktop only)');
 df.add(offlineDemo,'phase').name('Demo phase').listen().disable();
 df.add(offlineDemo,'placed').name('Furniture placed').listen().disable();
 df.add(offlineDemo,'atom').name('Target Atom').listen().disable();
 df.add(offlineDemo,'remaining').name('Next selection').listen().disable();
 df.add(offlineDemo,'spacing').name('Grid (m)').listen().disable();
 df.add(offlineDemo,'holdSeconds',1,120,1).name('Furniture time (s)');
 ctrl.add({enter:()=>furnitureController?.enterNearest(getState().rootPos)},'enter').name('Enter nearest furniture');
 ctrl.add({exit:()=>furnitureController?.requestExit(getState().rootPos,calcHeading(getState().rootRot))},'exit').name('Exit furniture');
 ctrl.add({refresh:()=>furnitureController?.requestRefresh(getState().rootPos,calcHeading(getState().rootRot))},'refresh').name('Refresh head target');
 ctrl.add(vrState,'followHMD').name('Track HMD (VR)');ctrl.add(vrState,'targetFrozen').name('Target frozen');
  const approach=gui.addFolder('Furniture approach / Newton observation');
  approach.add(approachVisual,'show').name('Show approach markers');
  for(const [key,name] of [
   ['phase','Sequence phase'],['atom','Selected furniture'],
   ['basicX','Basic target X (white)'],['basicY','Basic target Y (white)'],
   ['basicDistance','Distance to basic (m)'],['gateThreshold','Turn gate distance (m)'],
   ['nearestDistance','Nearest furniture (m)'],['turnError','Turn error (deg)'],
   ['turnThreshold','Turn gate angle (deg)'],
   ['policyTargetX','Active target X (green)'],['policyTargetY','Active target Y (green)'],
   ['localX','Actor target local X'],['localY','Actor target local Y'],
   ['facingX','Actor facing local X'],['facingY','Actor facing local Y'],
   ['policyOverride','Observation source']
  ])approach.add(approachDisplay,key).name(name).listen().disable();
  approachDisplay.turnThreshold=furnitureController.turnAngleDeg;
  approachDisplay.gateThreshold=furnitureController.basicGate;
  const visual=gui.addFolder('G1 Appearance (STL)');
 visual.add(visualSettings,'showSTL').name('STL meshes').onChange(refreshVisualVisibility);
 visual.add(visualSettings,'showColliders').name('Collision shapes').onChange(refreshVisualVisibility);
 const t=gui.addFolder('Location target');t.add(targetXY,'x',-5,5,.05).name('Target X');t.add(targetXY,'y',-5,5,.05).name('Target Y');
 // Read-only diagnostics; the green sphere still uses the *same* values that
 // are fed into the Walking policy observation.
 const nav=gui.addFolder('Walking safe target / Newton');
 nav.add(safeNavInfo,'mode').name('Navigation mode').listen().disable();
 nav.add(safeNavInfo,'obstacles').name('Nearby polygons').listen().disable();
 nav.add(safeNavInfo,'safeX').name('Safe target X (green)').listen().disable();
 nav.add(safeNavInfo,'safeY').name('Safe target Y (green)').listen().disable();
 nav.add(safeNavInfo,'searchRadius').name('Search radius (m)').listen().disable();
 nav.add(safeNavInfo,'directRadius').name('Direct LOS radius (m)').listen().disable();
 nav.add(safeNavInfo,'clearance').name('Clearance (m)').listen().disable();

 const p=gui.addFolder('Player direction');p.add(playerDirection,'angleDeg',-180,180,1).name('World angle');p.add(playerDirection,'distance',0,5,.05).name('Distance');p.add(playerDirection,'localX').listen().disable();p.add(playerDirection,'localY').listen().disable();
 const s=gui.addFolder('Simulation');
 const sp={policy:true,drives:true,gravity:true,timeScale:0.5,physicsHz:240,controlHz:30};
 s.add(sp,'policy').name('NN Policy').onChange(v=>policyEnabled=v);
 s.add(sp,'drives').name('Active Drives').onChange(v=>drivesEnabled=v);
 s.add(sp,'gravity').name('Gravity').onChange(v=>{gravityEnabled=v;model.opt.gravity[2]=v?-9.81:0;});
 s.add(sp,'timeScale',.1,2,.1).name('Time scale').onChange(v=>timeScale=v);
 s.add(sp,'physicsHz').disable();s.add(sp,'controlHz').disable();
 const tune=gui.addFolder('Newton-style Servo / Recovery');
 tune.add(debugTune,'kp',0,4,.05).name('Kp x');tune.add(debugTune,'kd',0,4,.05).name('Kd x');tune.add(debugTune,'force',.1,5,.1).name('Force x');
 tune.add(debugTune,'actionScale',0,2,.05).name('Action amplitude');tune.add(debugTune,'actionRate',0,30,.25).name('Action max rad/s');
 tune.add(debugTune,'smoothingMs',0,150,5).name('Smoothing ms');
 tune.add(debugTune,'policySteps',{'30 Hz':8,'60 Hz test':4,'120 Hz test':2}).onChange(value=>{
   policyRouter.noiseFrequency=SIM_HZ/Number(value);
 });
 // Existing Newton OU noise is injected into the *normalized* 29D action,
 // then scaled by exported a_std. All three policies share this controller.
 const noise=gui.addFolder('Action Noise (OU)');
 noise.add(policyRouter,'noiseEnabled').name('Enabled').onChange(enabled=>{
   if(!enabled)policyRouter.resetNoise();
 });
 noise.add(policyRouter,'noiseStd',0,.10,.0005).name('StdDev');
 noise.add(policyRouter,'noiseMs',0,1000,10).name('Corr. ms');
 const gg=gui.addFolder('VR Grab');
 gg.add(grab,'enabled').name('Enable grab').onChange(v=>{if(!v)grab.releaseAll();});
 gg.add(grab,'radius',.05,.8,.01).name('Grab radius (m)');
 gg.add(grab,'kp',0,3000,50).name('Grab Kp');
 gg.add(grab,'kd',0,100,5).name('Grab Kd');
 gg.add(grab,'maxForce',0,2000,50).name('Max force (N)');
 gg.add(grab,'leftStatus').name('Left grip').listen().disable();
 gg.add(grab,'rightStatus').name('Right grip').listen().disable();
 gg.add(grab,'peakForce').name('Peak grab (N)').listen().disable();
 const ct=gui.addFolder('XR Physical Hands');
 ct.add(xrHands,'enabled').name('Physical palm collision');
 ct.add(xrHands,'kp',0,2000,25).name('Position Kp');
 ct.add(xrHands,'kd',0,100,1).name('Position Kd');
 ct.add(xrHands,'maxForce',0,500,5).name('Max force (N)');
 ct.add(xrHands,'rotKp',0,30,.5).name('Rotation Kp');
 ct.add(xrHands,'rotKd',0,.5,.01).name('Rotation Kd');
 ct.add(xrHands,'maxTorque',0,10,.1).name('Max torque (Nm)');
 for(const side of ['left','right']){
  const palm=ct.addFolder(side==='left'?'Left Palm Rotation':'Right Palm Rotation');
  for(const axis of ['x','y','z'])palm.add(xrHands.rotationOffset[side],axis,-180,180,1).name(`${axis.toUpperCase()} offset (deg)`).listen();
  const reset={reset:()=>Object.assign(xrHands.rotationOffset[side],{x:0,y:0,z:0})};
  palm.add(reset,'reset').name('Reset rotation');
  palm.close();
 }
 ct.add(xrHands,'contact').name('Robot contact').listen().disable();
 const d=gui.addFolder('Diagnostics');for(const key of ['rootZ','rootSpeed','targetError','inferenceMs','realPolicyHz','actionDelta','clipCount'])d.add(debugTune,key).listen().disable();
}


let accum=0, physTick=0, resetGrace=120,lastStamp=0,lastInferStamp=0;
async function simulationTick(stamp){
 if(!running)return;
 applyXRSessionChange();
 if(resetRequested){resetRequested=false;resetHumanoid();}
 if(xrLive)handleXRTracking(latestXR);

 if(stamp-lastFpsTime>1000){
    document.getElementById('fpsDisplay').textContent=`FPS: ${frameCount}`;frameCount=0;lastFpsTime=stamp;
    const s=getState();debugTune.rootZ=s.rootPos[2];debugTune.rootSpeed=Math.hypot(...s.rootVel);
    document.getElementById('statInfo').textContent=`Physics 240Hz / Sim ${simulationSeconds.toFixed(2)}s / root z=${s.rootPos[2].toFixed(3)}m`;
 }
 // Policy+physics share a single deterministic simulated-time clock. Inference awaits, but sim time does not advance during await.
 let count=0;
 while(accum>=DT&&count<12){
   if(physTick%debugTune.policySteps===0){
      const cur=getState();
      const demoChange=xrLive?null:offlineDemo.update(cur.rootPos,performance.now(),false);
      if(demoChange==='started'||demoChange==='stopped'){
        resetTrackingAtDemoBoundary(demoChange==='started',cur.rootPos);
         if(demoChange==='stopped')placeLocalFurniture(cur.rootPos);
       }
      updateHMDTarget(cur);
      const heading=calcHeading(cur.rootRot);
      const hmd=(vrState.player&&performance.now()-vrState.received<3000)?vrState.player:null;
      const furnitureActive=furnitureController.update(cur.rootPos,heading,performance.now(),hmd,
            !policyRouter.recovering && cur.rootPos[2]>=policyRouter.fall,[targetXY.x,targetXY.y]);
      const mode=policyRouter.choose(cur.rootPos[2],furnitureActive);
      // Furniture is eligible only during EXIT; active/approach/turn stages
      // and Walking always use the GUI baseline. No GUI slider mutation.
      const noiseMode=!policyEnabled||!policyRouter.noiseEnabled?'disabled':
        mode==='recovery'?'recovery':
        mode==='furniture'&&furnitureController.stage==='exit'?'furniture_exit':'disabled';
      const noiseTransition=stallNoiseFallback.update(
        noiseMode,cur.rootPos,cur.rootRot,performance.now());
      if(noiseTransition==='boost'){
        console.log(`[Stall Noise] ${noiseMode} root stalled; OU StdDev ramps from ${policyRouter.noiseStd.toFixed(3)} toward ${stallNoiseFallback.maxStd.toFixed(3)}`);
      }else if(noiseTransition==='normal'){
        // Clear the high-amplitude OU state so it cannot bleed into normal
        // Furniture, Walking, or the next Recovery action.
        policyRouter.resetNoise();
        console.log(`[Stall Noise] OU StdDev -> ${policyRouter.noiseStd.toFixed(3)} (GUI baseline)`);
      }
      updateSafeTarget(cur);
      furnitureStatus.active=furnitureController.status();
      if(policyEnabled){
       try{
          const obs=buildObservation(mode,cur),start=performance.now();
          if(lastInferStamp>0)debugTune.realPolicyHz=1000/(start-lastInferStamp);
          lastInferStamp=start;currentAction=await runPolicy(mode,obs);
          debugTune.inferenceMs=performance.now()-start;
          applyActions(currentAction);
       }catch(e){console.error('ONNX inference:',e);policyEnabled=false;}
      }else applyActions(new Float32Array(humanoidData.init_dof_pos));
      if(xrLive!==xrRequested)break;
      if(xrLive)handleXRTracking(latestXR);
      const palmContact=xrLive&&xrHands.readContact();
      if(furnitureController.active){
       const head=[data.xpos[3*headBodyId],data.xpos[3*headBodyId+1],data.xpos[3*headBodyId+2]];
       const activeContact=xrLive&&(palmContact||Object.values(grab.hands).some(h=>h.body!==null&&performance.now()-h.at<=grab.timeoutMs&&h.trigger>.3));
       furnitureController.contactRefresh(cur.rootPos,head,heading,activeContact,performance.now());
      }
   }
   applyServoTargets();applyContactForces();mujoco.mj_step(model,data);
   simulationSeconds+=DT;accum-=DT;physTick++;count++;
   if(resetGrace>0)resetGrace--;
 }
 if(accum>DT*48)accum=DT*48; // avoid runaway backlog on slow devices
 const s=getState();// Do not auto-reset a fallen character: recovery policy must operate below 0.22m.
 if(resetGrace===0 && (s.rootPos[2]<-.5 || s.rootPos[2]>3 || !Number.isFinite(s.rootPos[2]))){resetHumanoid();}
}
// XR rendering never awaits a policy. At most one physics task may be in
// flight, and only the synchronous XR callback presents the stereo frame.
function frameLoop(stamp,frame){
 if(!running)return;
 if(xrRequested){
  try{latestXR=frame?xrInput.sample(frame,renderer.xr.getReferenceSpace(),stamp):null;}
  catch(e){latestXR=null;console.warn('[XR] tracking unavailable',e);}
  xrStatus.tracking=!!latestXR;
  xrOrigin.updateMatrixWorld(true);
 }
 // Accumulate wall time even while the previous inference is awaiting.
 // Physics consumes it in the single-flight task below.
 if(lastStamp!==0)accum=Math.min(DT*48,accum+Math.max(0,Math.min(.1,(stamp-lastStamp)/1000))*timeScale);
 lastStamp=stamp;
 frameCount++;
 if(!simBusy){
  simBusy=true;
  simulationTick(stamp).catch(e=>{console.error('[Simulation]',e);running=false;setStatus('Simulation failed: '+e.message);document.getElementById('loading').style.display='block';}).finally(()=>{simBusy=false;});
 }
 updateScene();
}
// Keep a single session request in flight, including Three.js setup.
function initXRButton(){
 const button=document.createElement('button');
 button.id='VRButton';button.type='button';button.disabled=true;
 Object.assign(button.style,{position:'fixed',bottom:'20px',left:'50%',transform:'translateX(-50%)',padding:'12px 24px',background:'#222',color:'#fff',border:'1px solid #fff',borderRadius:'4px',zIndex:'999'});
 document.body.appendChild(button);
 if(!window.isSecureContext||!navigator.xr){button.textContent='VR requires a secure context / WebXR';return;}
 let busy=false,supported=false;
 const refresh=()=>{button.disabled=busy||!supported;button.textContent=busy?'PLEASE WAIT…':!supported?'VR NOT SUPPORTED':renderer.xr.getSession()?'EXIT VR':'ENTER VR';};
 renderer.xr.addEventListener('sessionstart',refresh);
 renderer.xr.addEventListener('sessionend',refresh);
 button.textContent='CHECKING VR…';
 navigator.xr.isSessionSupported('immersive-vr').then(value=>{supported=value;refresh();}).catch(e=>{console.error('[XR] support check failed',e);refresh();});
 button.onclick=async()=>{
  if(busy||!supported)return;
  busy=true;refresh();let started=null;
  try{
   const active=renderer.xr.getSession();
   if(active){await active.end();}
   else{
    started=await navigator.xr.requestSession('immersive-vr',{requiredFeatures:['local-floor'],optionalFeatures:['bounded-floor','layers']});
    await renderer.xr.setSession(started);
   }
  }catch(e){
   console.error('[XR] session request/setup failed',e);
   if(started){try{await started.end();}catch(cleanup){console.warn('[XR] session cleanup',cleanup);}}
  }finally{busy=false;refresh();}
 };
}
async function init(){
 try{
    await loadOnnxModel();await initMuJoCo();initThree();
    setStatus('Loading G1 visual STL meshes ...');
    await loadG1VisualSTLs();
    initGUI();updateScene();
    document.getElementById('loading').style.display='none';running=true;
    renderer.setAnimationLoop(frameLoop);
    initXRButton();
 }catch(e){setStatus('Startup failed: '+e.message+'\nCheck browser Console');console.error(e);}
}
init();
