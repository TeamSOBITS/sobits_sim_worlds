#!/usr/bin/env python3
"""Write the world layout of a GPSR task: a base world plus the objects and people the command needs.

  generate_gpsr_world.py --base-world rcjo2025_arena --name gpsr_1                (a generated command)
  generate_gpsr_world.py --base-world rcjo2025_arena --name gpsr_1 --command "Bring me an apple from the long table"
  ros2 launch sobits_sim_worlds world.launch.py world:=gpsr_1

The command comes from the RoboCup@Home CommandGenerator (pip install --no-deps
git+https://github.com/RoboCupAtHome/CommandGenerator) unless --command gives one. An LLM then says what has to exist
at the start: asked through a ChatLlmRecognition action server (--llm-action; groq_ros serves groq_action, any server
of that action works), or read from --plan (a JSON file, no LLM). The layout is written to config/worlds/<name>.yaml
(or --output) and extends the base world, so it loads in Gazebo, Isaac Sim and MuJoCo like any world.
--print-prompt shows what the LLM would be asked and stops."""

import argparse
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.launch_utils import gz_world_file  # noqa: E402
from sobits_sim_worlds.worldgen import gpsr, layout, placement  # noqa: E402


def ask_llm(prompt, action, model, timeout=10.0):
    """The answer of a ChatLlmRecognition action server to a prompt."""
    import rclpy
    from rclpy.action import ActionClient
    from sobits_interfaces.action import ChatLlmRecognition

    rclpy.init()
    node = rclpy.create_node('gpsr_world_planner')
    try:
        client = ActionClient(node, ChatLlmRecognition, action)
        if not client.wait_for_server(timeout_sec=timeout):
            raise RuntimeError('no %r action server (ChatLlmRecognition): start groq_ros or another LLM server, '
                               'or pass --plan' % action)
        goal = ChatLlmRecognition.Goal()
        goal.room_name, goal.request, goal.model_name, goal.is_stack = 'gpsr_world_planner', prompt, model, False
        sent = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, sent)
        handle = sent.result()
        if handle is None or not handle.accepted:
            raise RuntimeError('%s did not accept the request' % action)
        done = handle.get_result_async()
        rclpy.spin_until_future_complete(node, done)
        if done.result() is None:
            raise RuntimeError('%s returned no result' % action)
        return done.result().result.result
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--base-world', required=True, help='world layout to extend (a name of config/worlds)')
    ap.add_argument('--name', help='name of the layout to write (config/worlds/<name>.yaml)')
    ap.add_argument('--output', help='layout file to write instead of config/worlds/<name>.yaml')
    ap.add_argument('--command', help='the task command (default: one from the RoboCup@Home CommandGenerator)')
    ap.add_argument('--category', default='', choices=['', 'people', 'objects'],
                    help='kind of generated command: any, without manipulation, with manipulation')
    ap.add_argument('--seed', type=int, help='the same command and placement again')
    ap.add_argument('--plan', help='JSON file with the plan, instead of asking an LLM')
    ap.add_argument('--llm-action', default='groq_action', help='ChatLlmRecognition action server to ask')
    ap.add_argument('--llm-model', default='openai/gpt-oss-120b', help='model name passed to the LLM server')
    ap.add_argument('--person-model', default=gpsr.PERSON_MODEL, help='model uri of the people placed')
    ap.add_argument('--print-prompt', action='store_true', help='print the LLM prompt and stop')
    args = ap.parse_args(argv)
    if not layout.exists(args.base_world):
        ap.error('--base-world %s is not a world layout (%s)' % (args.base_world, ', '.join(layout.names())))
    if not args.print_prompt and not (args.name or args.output):
        ap.error('give --name or --output')
    output = Path(args.output) if args.output else layout.LAYOUTS_DIR / (str(args.name) + '.yaml')
    if not args.print_prompt and not args.output and layout.exists(args.name):
        ap.error('%s is already a world layout' % args.name)

    know = gpsr.knowledge(args.base_world)
    command = args.command or gpsr.generate_command(know, args.category, args.seed)
    print('command:', command)
    prompt = gpsr.build_prompt(command, know)
    if args.print_prompt:
        print(prompt)
        return 0
    answer = Path(args.plan).read_text() if args.plan else ask_llm(prompt, args.llm_action, args.llm_model)
    plan = gpsr.parse_plan(answer, know, command)
    print('plan:', plan)

    world_sdf = gz_world_file(args.base_world) if plan['human_spawns'] else None
    try:
        specs = gpsr.plan_specs(plan, args.base_world, know, args.seed, args.person_model, world_sdf)
    finally:
        if world_sdf:
            os.unlink(world_sdf)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(placement.layout_text(layout.resolve(args.base_world).stem, specs,
                                            'GPSR command: %s' % command.replace('\n', ' ')))
    print('wrote %s (%d models); launch it: ros2 launch sobits_sim_worlds world.launch.py world:=%s'
          % (output, len(specs), output.stem if not args.output else output))
    return 0


if __name__ == '__main__':
    sys.exit(main())
