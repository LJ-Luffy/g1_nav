# Official model provenance

- Repository: <https://github.com/unitreerobotics/unitree_ros>
- Commit: `ccfc6fd8430a17ba3dacef9a1e2faf64ff3b0aee`
- Source: `robots/g1_description/g1_29dof_rev_1_0.urdf`
- Source URDF SHA-256: `c0ae739c640c3e2c00d1bdd8810b5d6e59601487bd1a3995859f9543269ee5c8`
- License: BSD-3-Clause (copied as `LICENSE`)

The URDF and its 35 referenced STL files are copied without geometric changes.
At launch time only each relative `meshes/...` URI is rewritten in memory to
`package://g1_description/meshes/...`, so RViz can resolve the installed files.
