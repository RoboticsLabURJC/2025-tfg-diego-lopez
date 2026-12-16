---
layout: single
title: "Policy Manager node"
date: 2026-10-29
excerpt: "Developing a new node to dynamically switch between policies"
categories: blog
---

After the conference ended, I continued working on improving the neural network. However, after two more unsuccessful training attempts, I decided to focus on a different task while considering how to improve the policy.

With this in mind, I started working on dynamic policy switching. Anticipating that substantial modifications would be required, and wanting to keep the previous node operational in case I decided to resume working on the box-carrying policy, I created a new node called `Policy_manager`.

Switching between policies in the previous node was a cumbersome process, as it required modifying several parameters in the `.hpp` file every time a different policy was used, especially when switching between policies designed for different tasks rather than different versions of the same policy. Therefore, I decided to take a new approach based on YAML configuration files.

In a new directory, `config`, I created a separate `.yaml` configuration file for each policy, containing the information required for its execution:

- Policy name
- Path to the policy's `.onnx` file
- Inference frequency
- Input name
- Output name
- Controlled joints
- Observed joints
- Policy inputs

Additionally, I created a separate robot configuration file, `robot.yaml`, containing the following parameters:

- Default policy
- Sensor timeout
- Default joint positions
- Joint action scale

Once the configuration files were defined, I started developing the new node.

During initialization, the node reads all the policy configuration files and generates a list of the available policies, which is published on the `/g1/locomotion/available_policies` topic.

The node then loads the default policy specified in `robot.yaml`. At this point, it behaves in the same way as the previous node. However, when a message is received on the `/g1/locomotion/set_policy` topic, it checks whether the requested policy is available.

If the requested policy is valid, the node initiates the switching process, creating a new timer to match the policy's inference frequency and configuring the corresponding inputs and outputs. The new policy is then tested before being activated. If the test is successful, the requested policy becomes active. Otherwise, the previous policy remains active.

The resulting active policy is published on the `/g1/locomotion/active_policy` topic. After switching policies, the velocity command is reset to `[0, 0, 0]` and remains at zero until a new velocity command is received.

Although the `walk_with_box` policy was not yet capable of successfully walking while carrying objects, it could still be used to validate the policy-switching mechanism, demonstrating that the new node worked as intended.

Finally, I created a new launch file, `policy_manager.launch.py`, to launch the new node.

## Summary

- **Developing the new `Policy_manager` node**
- **Implementing YAML-based policy and robot configuration**
- **Implementing and validating dynamic policy switching**
- **Creating a dedicated launch file**