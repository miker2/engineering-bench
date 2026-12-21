"""camstream: watch, snapshot and record cameras from a browser or a script.

Run the server with `camstream` (or `python -m camstream`); use
CamstreamClient to drive it from code.
"""

from .client import CamstreamClient, CamstreamError

__all__ = ["CamstreamClient", "CamstreamError"]
__version__ = "0.2.0"
