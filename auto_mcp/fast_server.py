"""Expose discovered ROS 2 topics through an MCP SSE server."""

import asyncio
import json
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_yaml
from rosidl_runtime_py.set_message import set_message_fields
from rosidl_runtime_py.utilities import get_interface
from mcp.server.fastmcp import FastMCP
from mcp.server.transport_security import TransportSecuritySettings
from starlette.responses import JSONResponse
import uvicorn

app = FastMCP('automcp', transport_security=TransportSecuritySettings(
    enable_dns_rebinding_protection=True,
    allowed_hosts=['localhost:*', '127.0.0.1:*', 'runtime:5000'],
    allowed_origins=[
        'http://localhost:*', 'http://127.0.0.1:*', 'http://runtime:5000',
    ],
))
topics = {}
messages = {}
publishers = {}
node: Node = None


@app.resource('automcp://topics', name='Topics', mime_type='application/json')
async def get_topics() -> str:
    """Return the discovered topic names and ROS interface types."""
    return json.dumps(topics)


@app.tool(name='get_topic_message')
async def get_message(topic: str) -> str:
    """Return the latest message as YAML, or an empty string before receipt."""
    message = messages.get(topic.lstrip('/'))
    return message_to_yaml(message) if message is not None else ''


@app.tool(name='send_topic_message')
async def send_message(topic: str, message: dict) -> str:
    """Publish a ROS message supplied as nested dictionaries and lists."""
    topic = topic.lstrip('/')
    if topic not in publishers:
        return f'Topic {topic} not found'
    typed_message = dict_to_msg(message, get_interface(topics[topic]))
    publishers[topic].publish(typed_message)
    return f'Message sent to topic {topic}'


@app.custom_route('/health', methods=['GET'])
async def health(request):
    """Report whether the ROS node and HTTP service are running."""
    ready = node is not None and rclpy.ok()
    return JSONResponse(
        {'ready': ready, 'topics': len(topics)}, status_code=200 if ready else 503,
    )


def dict_to_msg(values: dict, msg_type):
    """Use ROS's conversion for nested messages, arrays, and numeric types."""
    message = msg_type()
    set_message_fields(message, values)
    return message


def msg_callback_factory(topic: str):
    """Capture a distinct topic name for each subscription callback."""
    def set_message(message):
        messages[topic] = message
    return set_message


def run_introspect():
    """Allow DDS discovery to settle before taking the startup snapshot."""
    global node
    rclpy.init()
    node = Node('auto_mcp')
    node.get_logger().info('Discovering ROS 2 topics...')
    deadline = time.monotonic() + float(os.getenv('AUTOMCP_DISCOVERY_SECONDS', '3'))
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    for name, interfaces in node.get_topic_names_and_types():
        topics[name.lstrip('/')] = interfaces[0]
    node.get_logger().info(f'Discovered {len(topics)} topics')


def create_topic_endpoints():
    """Create subscriptions and publishers before opening the MCP endpoint."""
    for topic, interface in topics.items():
        try:
            msg_type = get_interface(interface)
            node.create_subscription(
                msg_type, '/' + topic, msg_callback_factory(topic),
                qos_profile_sensor_data,
            )
            publishers[topic] = node.create_publisher(msg_type, '/' + topic, 10)
        except Exception as exc:
            node.get_logger().error(f'Cannot expose topic {topic}: {exc}')


async def run_listener():
    """Process ROS callbacks without blocking the HTTP event loop."""
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0)
        await asyncio.sleep(0.001)


async def run_mcp():
    """Serve the constructed ASGI app alongside the ROS listener."""
    listener = asyncio.create_task(run_listener())
    try:
        config = uvicorn.Config(
            app.sse_app(), host='0.0.0.0', port=5000, log_level='info',
        )
        await uvicorn.Server(config).serve()
    finally:
        listener.cancel()
        await asyncio.gather(listener, return_exceptions=True)


def main():
    """Discover topics and run the bridge until shutdown."""
    try:
        run_introspect()
        create_topic_endpoints()
        asyncio.run(run_mcp())
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
