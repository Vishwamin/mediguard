import rclpy
from rclpy.node import Node
from mediguard_interfaces.srv import VerifyPrescription

from . import graph
from .safety import Decision, verify


class VerifyService(Node):
    def __init__(self):
        super().__init__("verify_prescription")
        self.driver = graph.connect()
        self.create_service(VerifyPrescription, "/verify_prescription", self.on_request)

    def on_request(self, req, res):
        try:
            # Reload every request so an outage can never use stale data.
            d = verify(req.symptom, req.active_medications, req.allergies,
                       req.history_confirmed, graph.load(self.driver))
        except Exception as e:  # any failure must block
            self.get_logger().error(f"verification failed: {e}")
            d = Decision(False, "knowledge base unavailable")
        res.approved, res.reason = d.approved, d.reason
        res.target_box_id, res.tag_id = d.box_id, d.tag_id
        self.get_logger().info(f"approved={d.approved} {d.reason}")
        return res


def main():
    rclpy.init()
    node = VerifyService()
    try:
        rclpy.spin(node)
    finally:
        node.driver.close()
        node.destroy_node()
        rclpy.try_shutdown()
