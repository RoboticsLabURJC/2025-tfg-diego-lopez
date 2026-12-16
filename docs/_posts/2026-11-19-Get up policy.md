---
layout: single
title: "Get Up policy"
date: 2026-11-19
excerpt: "Training a new policy to enable the robot to stand up after a fall"
categories: blog
---

After successfully training the `walk_with_box` policy, only one of the originally planned policies remained: a get-up policy.

This policy was different from the previous ones. I could no longer simply adapt the walking policy by removing the arms from its control and keeping them in a fixed position. Instead, I needed to develop a new policy from scratch.

First, I defined the policy inputs. In this case, all the robot's joints were required, while neither a velocity command (`Twist`) nor the base linear velocity was necessary.

Next, I defined the initial conditions for each training episode. Rather than using a fixed starting configuration, I wanted the robot to be capable of getting up from different fallen poses. Therefore, I randomized its initial configuration while ensuring that the robot's body remained in a roughly horizontal orientation.

I then defined the initial reward function, rewarding an increase in the body's height (z-coordinate) and penalizing excessive joint velocities to encourage smoother movements.

Since I was unsure whether the training would be successful, I initially ran shorter training sessions. After each session, I analyzed the robot's behavior, identified the main issues, and adjusted the reward function accordingly. I also introduced additional reward terms when necessary, such as encouraging the robot to keep its feet in contact with the ground and to maintain its default joint configuration once it had stood up.

After several rounds of training and reward refinement, I obtained a functional get-up policy. Thanks to the improved G1 simulation model, the policy was successfully transferred from MuJoCo to Gazebo, completing its development and validation in simulation.

## Summary

- **Developing a get-up policy from scratch**
- **Implementing randomized initial configurations**
- **Iteratively refining the reward function**
- **Successfully transferring and validating the policy in Gazebo**