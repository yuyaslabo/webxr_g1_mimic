Updated VaM Python Bridge - MVR2 contact-height output correction

1. Copy the original Newton g1_vam.calibration.json here. It is not included.
2. Keep vam_python_bridge.py, vam_udp_sender_original.py, bridge_config.json together.
3. Run python vam_python_bridge.py using the existing Newton Python environment.
4. Start the Web frontend, verify MVR2 and nonzero support_Z when standing.
5. Disable the experiment using vam_contact_height_enabled=false and restart.

WebSocket MVR2 = MVR1 pose (31 XYZ + 31 WXYZ + 29 DOF) + 31 support-Z N.
VFC1 is a separate VaM->Web external-force feedback path; unchanged.
UDP 9998 output shape is unchanged (19 CP x 7 float32).

Lightweight Bridge dependencies (PyTorch is NOT required):
    python -m pip install numpy scipy websockets

This package uses NumPy arrays throughout the Bridge retarget path.
The VaM contact height correction, MVR1/MVR2, and UDP 9998 formats are unchanged.
