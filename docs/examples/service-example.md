# Services

`service_example` has a client node that calls the service of a server node once per
second. Under rcllf the request and the response are LF connections. The request, its
handling by the server and the response callback run at one logical time, in this
order.

## What the package holds

- **Server node** `ServiceServerNode`: a service server on `process_data` with the
  type `custom_interfaces/srv/ProcessData`. Its callback
  `handle_process_data(request, response)` computes a sum or an average.
- **Client node** `ServiceClientNode`: a 1 s timer sends a request to `process_data`,
  in turn `sum` and `average`. A response callback logs the result.

```text
ServiceClientNode --[process_data: ProcessData]--> ServiceServerNode
```

## Run with stock ROS 2

The first start of the dev container builds this package:

```bash
docker compose run --rm dev ros2 launch service_example bringup.launch.py
```

```text
[service_server_node-1] [INFO] [...] [service_example.service_server]: Service server ready on 'process_data'
[service_client_node-2] [INFO] [...] [service_example.service_client]: Sending request: method='sum', 4 values
[service_server_node-1] [INFO] [...] [service_example.service_server]: Request: method='sum', 4 values
[service_client_node-2] [INFO] [...] [service_example.service_client]: Result: 6.00, success=true, message='Computed sum'
[service_client_node-2] [INFO] [...] [service_example.service_client]: Sending request: method='average', 4 values
[service_server_node-1] [INFO] [...] [service_example.service_server]: Request: method='average', 4 values
[service_client_node-2] [INFO] [...] [service_example.service_client]: Result: 1.52, success=true, message='Computed average'
```

The client sends one request per second. Each is followed by the server's log line and
the client's result.

## Run under rcllf

Inside the dev container (`docker compose run --rm dev`):

```bash
cd packages
colcon lf --package service_example && source install/setup.bash
ros2 lf launch service_example bringup
```

```text
Launching LF-controlled system: service_example/bringup
  Package: lf_generated_service_example_bringup
  Launch file: lf_bringup.launch.py
...
[Bringup-1] [INFO] [...] [service_example.service_server]: Service server ready on 'process_data'
[Bringup-1] [INFO] [...] [ros2_lf_binding]: Bound srv_send RID 1 (ServiceClientNode::timer_callback, period 1000000000 ns)
[Bringup-1] [INFO] [...] [ros2_lf_binding]: Bound service server RID 0 (ServiceServerNode::handle_process_data, service 'process_data')
[Bringup-1] [INFO] [...] [ros2_lf_binding]: Bound service client RID 2 (ServiceClientNode::process_data_response_callback, service 'process_data')
[Bringup-1] [INFO] [...] [service_example.service_client]: Sending request: method='sum', 4 values
[Bringup-1] [INFO] [...] [service_example.service_server]: Request: method='sum', 4 values
[Bringup-1] [INFO] [...] [service_example.service_client]: Result: 6.00, success=true, message='Computed sum'
[Bringup-1] [INFO] [...] [service_example.service_client]: Sending request: method='average', 4 values
```

Both nodes run in one generated program. The three `Bound` lines list the callbacks,
and the same requests and results follow.

## What to look at

- **The timer that sends a request.** The first `Bound` line names the client's timer
  `srv_send`. The analyzer saw that `timer_callback` calls `async_send_request`, so
  the reaction of this timer also reports the request to LF.
- **The generated LF program.** `lf-analysis/service_example/bringup/lf/Bringup.lf`
  holds one reactor per node. These are its reactions and connections for the
  service, without the code inside the reactions:

    ```text
    reactor ServiceClientNode_DefaultGroup
        timer t_timer_callback(1000 msec, 1000 msec)
        reaction(t_timer_callback) rcllf_bound -> process_data_req
        reaction(process_data_resp) rcllf_bound

    reactor ServiceServerNode_DefaultGroup
        reaction(process_data_req) rcllf_bound -> process_data_resp

    main reactor Bringup
        service_example_service_client.process_data_req -> service_example_service_server.process_data_req after 0
        service_example_service_server.process_data_resp -> service_example_service_client.process_data_resp after 0
    ```

    The client's first reaction runs `timer_callback` and writes the port
    `process_data_req`. The server's reaction reads that port and runs
    `handle_process_data`. The client's second reaction runs the response callback.

- **One logical time for the whole call.** A connection with `after 0` moves the
  receiving reaction to the next microstep, the counter that orders events at the
  same logical time. A request sent at logical time T and microstep m is handled at
  microstep m+1, and the response callback runs at microstep m+2. All three have the
  logical time T, so a node clock read in any of them returns the same value.
- **What the analyzer read.** In `lf-analysis/service_example/bringup/system.json` the
  server node lists the service under `service_servers` and the client node under
  `service_clients`. The top-level `communication.services` entry links the two.

## Next

- Next: [Actions](action-example.md) adds a goal that runs over many steps, with
  feedback for each step and a result at the end.
- Going deeper:
  [The Generated Program](../design/lf-generation.md#service-reactions) has the full
  mapping of services to LF.
