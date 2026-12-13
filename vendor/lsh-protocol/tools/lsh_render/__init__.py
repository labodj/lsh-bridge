"""Renderers shared by the standalone protocol CLI and its vendored copies."""

from .common import lower_camel_case
from .cpp import render_cpp_protocol, render_cpp_static_payloads, render_cpp_transport
from .markdown import render_protocol_markdown
from .typescript import render_ts_protocol
