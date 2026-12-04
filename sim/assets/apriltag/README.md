# Bin AprilTags (tag36h11)

`tag36h11_000NN.png`: tag id NN, 500 x 500 px, 8 x 8 module tag plus a 1-module white border (10 modules).
Ids per material (docs/mission-flow.md): can 30, plastic 31, paper 32.
`sim/view_mission.py` puts them on the bin fronts, 8 cm square (border included), centre 8.3 cm above the floor
(`TAG_Z` in `logicat_mission/test/mission_flow_world.py`).

Made with OpenCV 4.6 (`cv2.aruco.drawMarker(DICT_APRILTAG_36h11, id, 8)`, padded by one white module, nearest-neighbour
resize) and checked by reading them back with `cv2.aruco.detectMarkers`.
