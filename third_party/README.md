# Vendored dependencies

These source trees and model/data assets are used by CMake by default instead
of being cloned during configuration. Their `.git` metadata is omitted; the
upstream revisions are recorded here.

| Dependency | Upstream revision |
| --- | --- |
| Abseil | `fb3621f4f897824c0dbe0615fa94543df6192f30` |
| cereal | `ebef1e929807629befafbb2918ea1a08c7194554` |
| dm_control | `774f46182140106e22725914aad3c6299ed91edd` |
| GLFW | `7482de6071d21db77a7236155da44c172a7f6c9e` |
| GLM | `89e52e327d7a3ae61eb402850ba36ac4dd111987` |
| GoogleTest | `b514bdc898e2951020cbdca1304b75f5950d1f59` |
| MuJoCo | `088079eff0450e32b98ee743141780ed68307506` |
| libccd | `7931e764a19ef6b21b443376c699bbc9c6d4fba8` |
| lodepng | `b4ed2cd7ecf61d29076169b49199371456d4f90b` |
| MarchingCubeCpp | `f03a1b3ec29b1d7d865691ca8aea4f1eb2c2873d` |
| nlohmann/json | `v3.11.3` |
| Qhull | `0c8fc90d2037588024d9964515c1e684f6007ecc` |
| SdfLib | `1927bee6bb8225258a39c8cbf14e18a4d50409ae` |
| spdlog | `eb3220622e73a4889eee355ffa37972b3cac3df5` |
| tinyobjloader | `1421a10d6ed9742f5b2c1766d22faa6cfbc56248` |
| tinyxml2 | `9a89766acc42ddfa9e7133c7d81a5bda108a0ade` |
| MuJoCo Menagerie | `d82891f8b6c576f9f6a9df308f3a1155ebedbc40` |

Set `-DMJPC_USE_VENDORED_DEPENDENCIES=OFF` to let CMake fetch these dependencies
instead. Optional MuJoCo and SdfLib features may fetch additional dependencies
that are not needed by the default build.
