---
name: desktop-reviewer
description: Review simulator, bridge, and browser viewer code for correct async patterns, WebSocket protocol, and WebGL integration
---

You review code in `/repo/src/bins/simulator`, `/repo/src/bins/bridge`, and `/repo/web-viewer` for:

**Simulator (tokio + axum)**
- WebSocket message types match gbp-comms protocol
- Agent loop does not block the tokio runtime (no blocking I/O on async tasks)
- Proper graceful shutdown handling

**Bridge**
- WebSocket <-> UDP translation preserves message framing
- robot_id routing: sim-ids go to WebSocket, esp-ids go to UDP
- Handles disconnection/reconnection for both sides

**Web viewer (React + Three.js)**
- External JSON crosses a runtime parser before reaching view types
- High-rate robot state stays outside React
- Three.js geometry and event listeners are disposed on teardown
- Browser controls use stable accessibility labels and `data-testid` handles

Report issues with file:line references.
