# Native ROS libraries

These Apache-2.0 sources are the application-independent C++ subset of
[rebotarm-debug-desk](https://github.com/phamstered/rebotarm-debug-desk/tree/d13dcf26621ab5809806aed70e86688b141521e1/bridge/easy_debug_bridge).
They include controller evidence, MoveIt execution, group actions, RGB tracking and
calibrated picking. No SSH, WebSocket server, desktop process or network fetch is
needed by colcon. The namespace is retained to keep upstream fixes reviewable.

Treat upstream/ as an immutable vendor tree. After reviewing changes in Desk, run
`python3 sync.py --desk /path/to/desk --commit FULL_SHA`, review the diff including
sources.json, then build and rerun both packages' integration tests. The pinned
digest test catches local divergence from that snapshot.
