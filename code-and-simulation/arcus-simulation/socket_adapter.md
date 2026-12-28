# socket_adapter

`socket_adapter` (in arcus-simulation, `sim_ws/src/socket_adapter`) connects this machine's ROS 2 graph to the car's, through `foxglove_bridge`. It lets the GUI and tools in the container see the car's topics, send it commands, call its services and read or set its parameters, as if the car's nodes were local.

## Big picture

Two separate ROS 2 systems are involved:
- **the car** (the Jetson), which runs `foxglove_bridge`: it exposes the car's ROS 2 graph through a WebSocket (default port 8765), using the Foxglove WebSocket protocol (`foxglove.websocket.v1`);
- **this machine** (e.g. the Docker container), which runs `socket_adapter` and has its own ROS 2 graph.

```
car ROS 2  <->  foxglove_bridge  <->  WebSocket  <->  socket_adapter  <->  local ROS 2
```

| Direction | How |
| --- | --- |
| car -> local | subscribes to the channels the bridge advertises (CDR encoding) and republishes the raw bytes on local topics |
| local -> car | subscribes to local topics (serialized) and publishes them to the bridge with the `clientPublish` capability |
| services | every service the bridge advertises gets a local **proxy** service with the same name and type: a local call is forwarded to the car (`services` capability) and the car's answer is returned |
| parameters | ROS 2 parameters are services (`/<node>/get_parameters`, `/<node>/set_parameters`, ...), so they are forwarded like any service. On top of that, an empty local **stand-in node** is created for each remote node, because `ros2 param` refuses to talk to a node it can't see in the local graph. `ros2 param list / get / set / dump /<car_node>` then work from this machine. |

Messages are never decoded: they are forwarded as raw CDR bytes (ROS 2's wire format). It's fast, and the adapter only needs the type name, not the content. Services are the exception: rclpy can't serve them in raw form, so requests and responses are (de)serialized with `rclpy.serialization`.

## Parameters

Set with `--ros-args -p name:=value` or in `config/foxglove_adapter.yaml`.

| Parameter | Default | Meaning |
| --- | --- | --- |
| `url` | | WebSocket URL, e.g. `ws://<car-ip>:8765`. |
| `from_remote` | `[".*"]` | Regexes (full match) of remote topics to mirror locally. `"/odom"` matches only `/odom`, `"/camera/.*"` every topic under `/camera/`. |
| `to_remote` | | `TOPIC:TYPE` entries of local topics to send to the car, e.g. `"/cmd_vel:geometry_msgs/msg/Twist"`. |
| `local_prefix` | `""` | Prefix added to mirrored topics and services locally, e.g. `"/robot"`. |
| `latched_topics` | `["/tf_static", "/map", ".*_description"]` | Regexes (full match, on the remote name) of topics republished with `TRANSIENT_LOCAL` durability ("latched"), so subscribers that start late still get the last message. |
| `services_from_remote` | `[".*"]` | Regexes (full match) of remote services to make callable locally. |
| `param_nodes` | `true` | Create a local stand-in node for every remote node whose parameter services are forwarded. |
| `service_timeout` | `5.0` | Seconds to wait for the car's answer. On timeout or error a warning is logged and the caller gets an empty (default) response, because ROS 2 services have no way to return an error. |

Example:

```yaml
socket_adapter:
  ros__parameters:
    url: "ws://robot-ip:8765"
    from_remote: ["/scan", "/odom", "/camera/.*"]
    to_remote: ["/cmd_vel:geometry_msgs/msg/Twist"]
    local_prefix: "/robot"
    services_from_remote: [".*"]   # includes every node's parameter services
    param_nodes: true
    service_timeout: 5.0
```

## Design choices and good to know

- **Two worlds, one hand-off.** The WebSocket side runs in an asyncio event loop (one thread); ROS 2 callbacks run in a multi-threaded executor spinning in a daemon thread. Data crosses from rclpy to asyncio only through `call_soon_threadsafe`: asyncio objects must never be touched from another thread.
- **Multi-threaded executor + reentrant group.** A proxy service callback blocks until the car answers; the reentrant callback group lets several run at once, and keeps a slow call from blocking topic callbacks.
- **Loop protection.** A topic we send to the car is never mirrored back: otherwise we'd send `/cmd_vel`, the bridge would advertise it back, we'd republish it locally, our own subscription would see it and send it again, forever.
- **Latched topics.** `/tf_static`, `/map` or robot descriptions are published once and latched (`TRANSIENT_LOCAL`) on the car. Their subscribers require `TRANSIENT_LOCAL` too: a `VOLATILE` publisher is incompatible and they'd receive nothing.
- **Bounded outgoing queue** (1000 messages): when the network can't keep up, the oldest message is dropped so the freshest data gets through, and memory can't grow forever.
- **Publishers survive reconnections** (keyed by local topic name), so re-advertised topics never create duplicates. Subscription ids, the bridge's service ids and the proxies are per connection: they are rebuilt when the bridge advertises again.
- **Reconnection** with exponential backoff: 1, 2, 4, 8 s, then capped at 10 s. No message size limit on the WebSocket (images and point clouds are big).
- **Services that exist on both machines** (e.g. the same node runs on both, so both have `/joy/get_parameters`) are not mirrored: two servers on one name would answer at random. Only services with a local **server** count, not mere clients (a GUI's parameter client waiting for a remote service must not block its mirroring), so the adapter asks each local node for its servers instead of the graph-wide list, which includes clients.
- **Stand-in nodes** have no parameter services of their own (they'd clash with the forwarded ones). The launch starts the adapter with `-r __node:=socket_adapter`, a global remap that would rename the stand-ins too, so they're created with `use_global_arguments=False`.
- **Late binding.** Callbacks created in loops bind the current values explicitly (`chan_id=chan_id`), otherwise every callback would use the last topic of the loop.
- **Ctrl+C.** rclpy's own SIGINT handler only shuts ROS down, and the asyncio loop would keep running. It is disabled, so Python raises `KeyboardInterrupt` in the main thread and the orderly shutdown runs.

## Protocol details

Text frames are JSON control messages (`op`: `serverInfo`, `advertise`, `advertiseServices`, `unadvertiseServices`, `status`, ...). The client must announce the `foxglove.websocket.v1` sub-protocol during the handshake. `serverInfo` lists the bridge's capabilities: `clientPublish` is needed to send data. Older bridges don't give a service's encoding; it's CDR then.

Binary frames, little-endian:

| Frame | Layout |
| --- | --- |
| message data (server -> client, opcode 0x01) | `B` opcode, `I` subscription id, `Q` timestamp (ns), then the CDR payload |
| client message data (client -> server, opcode 0x01) | `B` opcode, `I` channel id, then the CDR payload |
| service call request (client -> server, 0x02) and response (server -> client, 0x03) | `B` opcode, `I` service id, `I` call id, `I` encoding length, the encoding (`cdr`), then the CDR payload |

Channel ids (for `to_remote`) and subscription ids are numbers the adapter picks (1, 2, 3, ...); the bridge uses them to route binary messages. Call ids match a response to its request.
