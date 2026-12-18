# Third-Party Notices — Robot Kinematics & Visual Mesh Assets

Trạng thái: CURRENT — BSD-3-Clause attribution for normalized robot visual meshes
Last updated: 2026-12-11

All 21 binary STL meshes under `config/robots/meshes/` are normalized to millimeters (mm),
verified against `ROBOT_MESHES_SHA256.txt`, and redistributed under the **BSD 3-Clause License**
from upstream ROS-Industrial robot support packages.

---

## 1. Yaskawa Motoman MA2010 (`yaskawa_ma2010`)
- **Upstream package:** ROS-Industrial `motoman_ma2010_support` (`ros-industrial/motoman`)
- **License:** BSD-3-Clause
- **Assets:** `meshes/yaskawa_ma2010/{base_link,link_1_s,link_2_l,link_3_u,link_4_r,link_5_b,link_6_t}.stl`
- **Modifications:** Converted vertex coordinates from meters (m) to millimeters (mm), recomputed
  unit face normals, and normalized binary STL headers (`header != "solid"`).

## 2. KUKA KR 10 R1420 (`kuka_kr10r1420`)
- **Upstream package:** ROS-Industrial `kuka_kr10_support` (`ros-industrial/kuka_experimental`)
- **License:** BSD-3-Clause
- **Assets:** `meshes/kuka_kr10r1420/{base_link,link_1,link_2,link_3,link_4,link_5,link_6}.stl`
- **Modifications:** Converted vertex coordinates from meters (m) to millimeters (mm), recomputed
  unit face normals, normalized binary STL headers (`header != "solid"`), and simplified
  `base_link.stl` via Quadric Error Metrics (QEM) from 70,010 triangles to `<= 32,000` triangles
  with verified two-sided Hausdorff deviation `< 0.25 mm` to comply with the HMI 3D viewport triangle cap.

## 3. Yaskawa Motoman GP110 (`yaskawa_gp110`)
- **Upstream package:** ROS-Industrial `motoman_gp110_support` (`ros-industrial/motoman`)
- **License:** BSD-3-Clause
- **Assets:** `meshes/yaskawa_gp110/{base_link,link_1_s,link_2_l,link_3_u,link_4_r,link_5_b,link_6_t}.stl`
- **Modifications:** Converted vertex coordinates from meters (m) to millimeters (mm), recomputed
  unit face normals, and normalized binary STL headers (`header != "solid"`).

---

## BSD 3-Clause License Text

Copyright (c) ROS-Industrial Consortium, Southwest Research Institute, TU Delft, and contributors.
All rights reserved.

Redistribution and use in source and binary forms, with or without modification, are permitted
provided that the following conditions are met:

1. Redistributions of source code must retain the above copyright notice, this list of conditions
   and the following disclaimer.
2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions
   and the following disclaimer in the documentation and/or other materials provided with the
   distribution.
3. Neither the name of the copyright holder nor the names of its contributors may be used to
   endorse or promote products derived from this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR
IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND
FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR
CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER
IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT
OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
