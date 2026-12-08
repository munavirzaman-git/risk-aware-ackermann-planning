# Vehicle meshes

`prius_hybrid/` is generated from the Gazebo Fuel model "Prius Hybrid" (Open Robotics) by
`../scripts/import_vehicle_mesh.py`. Source, licence and modifications are recorded in
`prius_hybrid/ATTRIBUTION.md`. Meshes are visual only; collision geometry is defined in the URDF.
Licence of the Fuel model (checked 2026-12-08 via the Fuel API): Creative Commons Zero v1.0 Universal.

Regenerate:

    gz fuel download -u "https://fuel.gazebosim.org/1.0/OpenRobotics/models/Prius Hybrid"
    python3 src/av_description/scripts/import_vehicle_mesh.py \
        "$HOME/.gz/fuel/fuel.gazebosim.org/openrobotics/models/prius hybrid/3" \
        src/av_description/meshes/prius_hybrid --license "Creative Commons Zero v1.0 Universal (CC0 1.0)"

Without the meshes, launch with `visual:=primitive`.
