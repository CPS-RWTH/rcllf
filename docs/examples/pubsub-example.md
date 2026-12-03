# Publish and Subscribe

`pubsub_example` sends a message from one node to another over a topic. Under rcllf,
the subscriber's callback runs once for every publish, at the logical time of that
publish and with the message of that publish.

## What the package holds

- **Publisher node** `PublisherNode`: a 500 ms timer whose callback publishes a
  `custom_interfaces/msg/SensorData` message on `sensor_data`.
- **Subscriber node** `SubscriberNode`: a subscription on `sensor_data` whose callback
  logs the values.

The package has four launch files, so `colcon lf --package pubsub_example` generates
four programs:

| Launch file | What it starts |
|---|---|
| `bringup.launch.py` | both nodes |
| `publisher_node.launch.py` | the publisher alone |
| `subscriber_node.launch.py` | the subscriber alone |
| `long_names.launch.py` | both nodes, under names of more than 40 characters |

## Run it

`pubsub_example` is the package of Getting Started, and its runs with the recorded
output are there:

- [Quickstart, step 2](../getting-started/index.md#2-run-the-example-as-stock-ros-2):
  `bringup.launch.py` as stock ROS 2 and under rcllf, and how the output differs.
- [Your First LF Run](../getting-started/first-lf-run.md): the conversion steps one at
  a time, the generated LF program and `system.json`.

## Next

- Next: [Parameters](parameter-example.md) adds parameter values that the launch file
  loads from a YAML file.
- Going deeper: [Publication Correspondence](../features/correspondence.md) says on
  which topics a callback receives exactly the message of each publish.
