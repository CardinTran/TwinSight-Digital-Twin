#  Copyright 2020 Unity Technologies
#
#  Licensed under the Apache License, Version 2.0 (the "License");
#  you may not use this file except in compliance with the License.
#  You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
#  Unless required by applicable law or agreed to in writing, software
#  distributed under the License is distributed on an "AS IS" BASIS,
#  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
#  See the License for the specific language governing permissions and
#  limitations under the License.

import rclpy
import re
import time

from rclpy.serialization import deserialize_message, serialize_message
from std_srvs.srv import Trigger

from .communication import RosSender


class RosService(RosSender):
    """
    Class to send messages to a ROS service.
    """

    def __init__(self, service, service_class):
        """
        Args:
            service:        The service name in ROS
            service_class:  The service class in catkin workspace
        """
        strippedService = re.sub("[^A-Za-z0-9_]+", "", service)
        node_name = f"{strippedService}_RosService"
        RosSender.__init__(self, node_name)

        self.service_topic = service
        self.cli = self.create_client(service_class, service)
        self.req = service_class.Request()

    def send(self, data):
        """
        Takes in serialized message data from source outside of the ROS network,
        deserializes it into it's class, calls the service with the message, and returns
        the service's response.

        Args:
            data: The already serialized message_class data coming from outside of ROS

        Returns:
            service response
        """
        message_type = type(self.req)
        # Unity's generated TriggerRequest sends just the CDR encapsulation.
        # Humble adds a uint8 placeholder to otherwise empty IDL structs.
        if message_type is Trigger.Request and data in (b"\x00\x01\x00\x00", b"\x00\x00\x00\x00"):
            data = serialize_message(self.req)
        try:
            message = deserialize_message(data, message_type)
        except Exception as exc:
            self.get_logger().error(
                f"{self.service_topic}: could not deserialize {message_type.__name__} ({len(data)} bytes): {exc}"
            )
            return None

        if not self.cli.service_is_ready():
            self.get_logger().error(
                "Ignoring service call to {} - service is not ready.".format(self.service_topic)
            )
            return None

        future = self.cli.call_async(message)
        deadline = time.monotonic() + 3

        while rclpy.ok() and time.monotonic() < deadline:
            if future.done():
                try:
                    return future.result()
                except Exception as e:
                    self.get_logger().error(f"{self.service_topic}: service call failed: {e}")
                    return None
            time.sleep(0.005)

        self.cli.remove_pending_request(future)
        self.get_logger().error(f"{self.service_topic}: service response timed out")
        return None

    def unregister(self):
        """

        Returns:

        """
        self.destroy_client(self.cli)
        self.destroy_node()
