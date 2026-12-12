"""Host side of the Sensorium sensor node: transports, protocol client, MCP server."""
from .client import DeviceClient, DeviceError
from .transport import SerialTransport, discover

__all__ = ["DeviceClient", "DeviceError", "SerialTransport", "discover"]
