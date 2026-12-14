Put pre-generated Newton compound-box MJCF colliders here:
    atom_<AtomID>.xml          (e.g. atom_2167911.xml)

Recommended for a Newton env with envbox_simplify_apply: true:
    atom_2167911.xml               <- __simplify_preview/atom_2167911.xml
    reference/atom_2167911.xml     <- ORIGINAL atom_2167911.xml (optional floor reference)
This matches FurnitureGeometry's floor_reference_file behavior.

The setup script creates manifest.json when npm run dev or npm run build runs.
After adding or removing XML files, restart npm run dev (or rebuild).

Only one <worldbody><body> holding <geom type="box" pos="..." quat="w x y z" size="half_x half_y half_z" /> is supported.
No UDP 9002 shape-registration packets are required; ENV1 UDP 9001 poses still update the shape during operation.
Missing Atom IDs receive NO fallback proxy box.
