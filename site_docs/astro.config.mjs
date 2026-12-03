// @ts-check
import { defineConfig } from 'astro/config';
import starlight from '@astrojs/starlight';

// https://astro.build/config
export default defineConfig({
  site: 'https://taruntom1.github.io',
  base: '/riggu_ws',
  integrations: [
    starlight({
      title: 'riggu · RIG Docs',
      description:
        'Complete ROS 2 Jazzy guide for riggu, the differential-drive robot built by the RIG college robotics club.',
      logo: {
        src: './src/assets/riggu-logo.svg',
        alt: 'riggu robot mark',
      },
      favicon: '/favicon.svg',
      social: [
        {
          icon: 'github',
          label: 'GitHub',
          href: 'https://github.com/taruntom1/riggu_ws',
        },
      ],
      editLink: {
        baseUrl: 'https://github.com/taruntom1/riggu_ws/edit/main/site_docs/',
      },
      customCss: ['./src/styles/custom.css'],
      sidebar: [
        {
          label: '1. ROS 2 & Robotics Primer',
          items: [
            { label: 'What is ROS 2?', slug: 'primer/what-is-ros2' },
            { label: 'Coordinate Frames & TF', slug: 'primer/frames-and-tf' },
            { label: 'Workspaces, Packages & colcon', slug: 'primer/workspace-and-colcon' },
            { label: 'Networking with rmw_zenoh', slug: 'primer/zenoh-networking' },
          ],
        },
        {
          label: '2. Getting Started (Simulator)',
          items: [
            { label: 'Prerequisites & Setup', slug: 'getting-started/setup' },
            { label: 'Drive in the Simulator', slug: 'getting-started/first-drive' },
            { label: 'Mapping & Navigation', slug: 'getting-started/mapping-and-navigation' },
            { label: 'Autonomous Exploration', slug: 'getting-started/exploration' },
            { label: 'VS Code & Debugging', slug: 'getting-started/vscode' },
          ],
        },
        {
          label: '3. Architecture & Deep Dives',
          items: [
            { label: 'System Overview', slug: 'architecture/overview' },
            { label: 'Robot Description & robot.yaml', slug: 'architecture/robot-description' },
            { label: 'Motion Control & Safety', slug: 'architecture/motion-and-safety' },
            { label: 'Odometry & 2D EKF', slug: 'architecture/odometry-and-ekf' },
            { label: 'SLAM & Nav2 Stack', slug: 'architecture/slam-and-nav2' },
            { label: 'Frontier Exploration', slug: 'architecture/frontier-exploration' },
          ],
        },
        {
          label: '4. Hardware & Real Robot',
          items: [
            { label: 'Hardware Overview', slug: 'robot/hardware' },
            { label: 'Lab Safety Rules', slug: 'robot/safety' },
            { label: 'Connecting (Tailscale & Offline)', slug: 'robot/connecting' },
            { label: 'Gamepad Controls & Pairing', slug: 'robot/gamepad' },
            { label: 'Daily Robot Operations', slug: 'robot/operations' },
            { label: 'Pi Setup & Calibration', slug: 'robot/setup-and-calibration' },
          ],
        },
        {
          label: '5. Contributing',
          items: [
            { label: 'Git Workflow & PRs', slug: 'contributing/git-and-prs' },
            { label: 'Making Changes & New Packages', slug: 'contributing/making-changes' },
            { label: 'Testing & Linting', slug: 'contributing/testing-and-linting' },
            { label: 'Starter Projects', slug: 'contributing/starter-projects' },
          ],
        },
        {
          label: '6. Reference & Troubleshooting',
          items: [
            { label: 'CLI Cheatsheet (./riggu)', slug: 'reference/cli-cheatsheet' },
            { label: 'ROS 2 Interface Reference', slug: 'reference/ros-interface' },
            { label: 'Tuning Guide', slug: 'reference/tuning' },
            { label: 'Troubleshooting', slug: 'reference/troubleshooting' },
            { label: 'Glossary', slug: 'reference/glossary' },
          ],
        },
      ],
    }),
  ],
});
