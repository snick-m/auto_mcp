"""Verify MCP discovery, sensor reads, publishing, and simulated motion."""

import asyncio
import json

from mcp import ClientSession
from mcp.client.sse import sse_client
import yaml


def text_result(result):
    if result.isError:
        raise AssertionError(result)
    structured = result.structuredContent
    if structured and 'result' in structured:
        return structured['result']
    return ''.join(block.text for block in result.content if block.type == 'text')


async def main():
    async with sse_client('http://runtime:5000/sse') as streams:
        async with ClientSession(*streams) as session:
            await session.initialize()
            tools = {tool.name for tool in (await session.list_tools()).tools}
            assert {'get_topic_message', 'send_topic_message'} <= tools, tools
            resource = await session.read_resource('automcp://topics')
            topics = json.loads(resource.contents[0].text)
            assert {'cmd_vel', 'odom', 'scan', 'clock'} <= topics.keys(), topics

            async def read(topic):
                for _ in range(50):
                    result = await session.call_tool('get_topic_message', {'topic': topic})
                    value = text_result(result)
                    if value:
                        return yaml.safe_load(value)
                    await asyncio.sleep(0.1)
                raise AssertionError(f'No cached message for {topic}')

            scan = await read('scan')
            assert len(scan['ranges']) == 360, len(scan['ranges'])
            assert any(0.1 < distance < 10 for distance in scan['ranges'])
            start = (await read('odom'))['pose']['pose']['position']['x']
            try:
                # JSON integer zeros exercise conversion to ROS floating-point fields.
                result = await session.call_tool('send_topic_message', {
                    'topic': 'cmd_vel',
                    'message': {'linear': {'x': 0.2, 'y': 0, 'z': 0}, 'angular': {'z': 0}},
                })
                assert 'Message sent' in text_result(result)
                for _ in range(100):
                    await asyncio.sleep(0.1)
                    end = (await read('odom'))['pose']['pose']['position']['x']
                    if end - start > 0.03:
                        break
                else:
                    raise AssertionError(f'Robot did not move: {start} -> {end}')
            finally:
                text_result(await session.call_tool('send_topic_message', {
                    'topic': '/cmd_vel', 'message': {'linear': {'x': 0}, 'angular': {'z': 0}},
                }))
            print(f'MCP tools/resources, lidar, and motion verified ({end - start:.3f} m).')


if __name__ == '__main__':
    asyncio.run(main())
