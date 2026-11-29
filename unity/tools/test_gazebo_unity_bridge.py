import asyncio
import base64
import struct
import unittest

from gazebo_unity_bridge import BridgeHub


class FakeNode:
    def __init__(self):
        self.gas, self.thermal = [], []

    def publish_gas(self, ppm):
        self.gas.append(ppm)

    def publish_thermal(self, width, height, raw, is_bigendian):
        self.thermal.append((width, height, raw, is_bigendian))


class UnityToRosTests(unittest.TestCase):
    def setUp(self):
        self.loop = asyncio.new_event_loop()
        self.hub = BridgeHub(self.loop)
        self.node = FakeNode()
        self.hub.ros_node = self.node

    def tearDown(self):
        self.loop.close()

    def publish(self, topic, msg):
        async def run():
            self.hub.handle_unity_publish(None, topic, msg)
            await asyncio.sleep(0)
        self.loop.run_until_complete(run())

    def test_gas_goes_to_ros(self):
        self.publish("/gas/concentration", {"data": 12.5})
        self.assertEqual(self.node.gas, [12.5])

    def test_invalid_gas_is_dropped(self):
        for bad in (float("nan"), float("inf"), -1.0, "x", None):
            self.publish("/gas/concentration", {"data": bad})
        self.publish("/gas/concentration", {})
        self.assertEqual(self.node.gas, [])

    def test_radiometric_thermal_goes_to_ros(self):
        raw = struct.pack("<4f", 22.0, 22.0, 85.0, 22.0)
        self.publish("/thermal/image", {"width": 2, "height": 2, "encoding": "32FC1", "is_bigendian": False,
                                        "data": base64.b64encode(raw).decode()})
        self.assertEqual(self.node.thermal, [(2, 2, raw, False)])

    def test_thermal_with_wrong_size_is_dropped(self):
        raw = struct.pack("<3f", 22.0, 22.0, 85.0)
        self.publish("/thermal/image", {"width": 2, "height": 2, "data": base64.b64encode(raw).decode()})
        self.assertEqual(self.node.thermal, [])


if __name__ == "__main__":
    unittest.main()
