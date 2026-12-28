# Provenance inventory

This inventory describes the known local source of the initial assets. It does not infer a public upstream URL or grant redistribution rights.

| Material | Known source | Treatment |
| --- | --- | --- |
| `src/cleaner_bringup/maps/house.png` | House map from the earlier educational ROS 2 project, carried through `/opt/ros2_ws`; two narrow entrances were widened in that project | Inherited/adapted asset; original author and redistribution terms still require confirmation |
| `src/cleaner_description/urdf/cleaner.urdf` | Vacuum model assembled from primitive geometry during the preceding project session | Adapted to SI scale for this repository; retain this provenance when selecting a license |
| Python domain code and ROS adapters | Written for the new package structure | Track changes through the local Git history; select license terms with the project owner |
| ROS action/message/service definitions, launch and configuration | Written for the new package structure, retaining documented game concepts | Track changes through the local Git history |

Package metadata uses `LicenseRef-Project-Notice`. The applicable notice is [LICENSE-NOTICE.md](../LICENSE-NOTICE.md). An SPDX-style reference records the project's current notice; it is not a substitute for determining the rights to each inherited asset.
