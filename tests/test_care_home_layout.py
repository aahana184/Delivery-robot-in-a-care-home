"""Physical route/clearance checks, not a navigation map or localisation input."""
from collections import deque
from pathlib import Path
import math
import unittest
import xml.etree.ElementTree as ET

SHARE = Path(__file__).resolve().parents[1] / 'ros2_ws/src/carehome_simulation'


def collision_boxes(blocked=False):
    model = ET.parse(SHARE / 'models/care_home/model.sdf').getroot().find('model')
    if blocked:
        model = list(model.findall('link')) + list(ET.parse(
            SHARE / 'models/doorway_trolley/model.sdf').getroot().findall('model/link'))
    else:
        model = model.findall('link')
    boxes = []
    for link in model:
        pose = [float(x) for x in link.findtext('pose', '0 0 0 0 0 0').split()]
        for collision in link.findall('collision'):
            size = collision.findtext('geometry/box/size')
            if size is None:
                continue
            sx, sy, sz = map(float, size.split())
            if pose[2] - sz / 2 < 0.18 < pose[2] + sz / 2:
                boxes.append((pose[0] - sx/2, pose[0] + sx/2,
                              pose[1] - sy/2, pose[1] + sy/2))
    return boxes


def occupied(boxes, x, y, radius=0.2):
    return any(math.hypot(max(lo_x-x, 0, x-hi_x), max(lo_y-y, 0, y-hi_y))
               <= radius for lo_x, hi_x, lo_y, hi_y in boxes)


def reachable(boxes):
    # 10 cm sampling and a conservative 40 cm swept diameter, beyond the robot.
    start = (-31, -40)
    seen = {start}
    queue = deque([start])
    while queue:
        x, y = queue.popleft()
        for cell in ((x-1,y), (x+1,y), (x,y-1), (x,y+1)):
            if cell in seen or not (-48 <= cell[0] <= 48 and -58 <= cell[1] <= 58):
                continue
            if not occupied(boxes, cell[0]/10, cell[1]/10):
                seen.add(cell)
                queue.append(cell)
    return seen


class CareHomeLayoutTests(unittest.TestCase):
    def test_normal_world_has_open_routes_to_all_rooms_and_kitchen(self):
        seen = reachable(collision_boxes())
        for cell in ((25,-40), (25,0), (25,40), (-31,40)):
            with self.subTest(destination=cell):
                self.assertIn(cell, seen)

    def test_trolley_blocks_only_room_two_and_preserves_corridor(self):
        boxes = collision_boxes(blocked=True)
        seen = reachable(boxes)
        self.assertNotIn((25,0), seen)
        for cell in ((25,-40), (25,40), (-31,40), (0,0)):
            self.assertIn(cell, seen)
        self.assertTrue(occupied(boxes, 1.275, 0))

    def test_doorways_have_no_barriers_and_allow_turning_sweep(self):
        boxes = collision_boxes()
        for y in (-4, 0, 4):
            for x in (0, 0.8, 1.275, 1.8, 2.5):
                self.assertFalse(occupied(boxes, x, y, radius=0.2), (x,y))
        self.assertFalse(occupied(boxes, -3.1, -4, radius=0.3))

    def test_physical_geometry_matches_visuals_and_intersects_lidar_height(self):
        for name in ('care_home', 'doorway_trolley'):
            root = ET.parse(SHARE / f'models/{name}/model.sdf').getroot()
            for link in root.findall('model/link'):
                # Colour patches intentionally have no physical thickness.
                if link.get('name').endswith('_zone'):
                    self.assertIsNone(link.find('collision'))
                    continue
                collisions = link.findall('collision')
                self.assertTrue(collisions, link.get('name'))
                for collision in collisions:
                    visual = link.find(f"visual[@name='{collision.get('name').replace('_collision', '_visual')}']")
                    self.assertIsNotNone(visual, link.get('name'))
                    self.assertEqual(
                        ET.canonicalize(ET.tostring(collision.find('geometry')), strip_text=True),
                        ET.canonicalize(ET.tostring(visual.find('geometry')), strip_text=True))
                if link.get('name') != 'floor':
                    z = float(link.findtext('pose').split()[2])
                    height = float(link.findtext('collision/geometry/box/size').split()[2])
                    self.assertLess(z-height/2, 0.18)
                    self.assertGreater(z+height/2, 0.18)

    def test_sdf_children_have_unique_names(self):
        for name in ('care_home', 'doorway_trolley'):
            root = ET.parse(SHARE / f'models/{name}/model.sdf').getroot()
            for link in root.findall('model/link'):
                names = [item.get('name') for item in link if item.get('name')]
                self.assertEqual(len(names), len(set(names)), link.get('name'))

    def test_variants_share_layout_and_start_in_nurse_station(self):
        for name in ('care_home', 'care_home_blocked'):
            world = ET.parse(SHARE / f'worlds/{name}.sdf').getroot().find('world')
            uris = [item.findtext('uri') for item in world.findall('include')]
            self.assertIn('model://care_home', uris)
            self.assertEqual('model://doorway_trolley' in uris, name.endswith('blocked'))
            robot = next(item for item in world.findall('include')
                         if item.findtext('name') == 'carehome_robot')
            self.assertEqual(list(map(float, robot.findtext('pose').split())),
                             [-3.1, -4, 0.02, 0, 0, 0])


if __name__ == '__main__':
    unittest.main()
