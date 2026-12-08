#!/usr/bin/env python3
"""Write the task of a GPSR command: the objects and people the command needs in a base world.

  generate_gpsr_task.py --base-world rcjo2025_arena --name gpsr_1                (a generated command)
  generate_gpsr_task.py --base-world rcjo2025_arena --name gpsr_1 --command "Bring me an apple from the long table"
  ros2 launch sobits_sim_worlds world.launch.py world:=rcjo2025_arena task:=gpsr_1

The command comes from the RoboCup@Home CommandGenerator (pip install --no-deps
git+https://github.com/RoboCupAtHome/CommandGenerator) unless --command gives one. An LLM then says what has to exist
at the start. Any model works, through one of two doors (--llm, with --llm-model):
  - a ChatLlmRecognition action server: groq_ros (groq_action), ollama_ros (ollama_action), or any other; without
    --llm the one that is running is used
  - an OpenAI-compatible HTTP endpoint, --llm http://localhost:11434/v1/chat/completions (Ollama, llama.cpp, vLLM,
    Groq, OpenAI, ...); the API key, if one is needed, is read from $LLM_API_KEY
--plan <file>.json reads the answer from a file instead (no LLM). The task is written to config/tasks/<name>.yaml (or
--output), for world: <base world>: the objects stand on their furniture (on_surface), the people are static models at
a world pose. A launch with task:= starts the world with them in Gazebo, Isaac Sim and MuJoCo; a world reset spawns
them too. --print-prompt shows what the LLM would be asked and stops."""

import argparse
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.launch_utils import gz_world_file  # noqa: E402
from sobits_sim_worlds.scene import spec  # noqa: E402
from sobits_sim_worlds.worldgen import gpsr, layout, placement  # noqa: E402


ACTION_TYPE = 'sobits_interfaces/action/ChatLlmRecognition'


def ask_action(prompt, action, model, timeout=10.0):
    """The answer of a ChatLlmRecognition action server to a prompt. action '' = the one server of that action type
    that is running, whatever it is called (groq_action of groq_ros, ollama_action of ollama_ros, ...)."""
    import time

    import rclpy
    from rclpy.action import ActionClient, get_action_names_and_types
    from sobits_interfaces.action import ChatLlmRecognition

    rclpy.init()
    node = rclpy.create_node('gpsr_world_planner')
    try:
        if not action:
            found, end = [], time.time() + timeout
            while not found and time.time() < end:
                rclpy.spin_once(node, timeout_sec=0.2)
                found = sorted(name for name, types in get_action_names_and_types(node) if ACTION_TYPE in types)
            if len(found) != 1:
                raise RuntimeError('%s; pass --llm <action name or URL>, or --plan' % (
                    'several LLM action servers are running (%s)' % ', '.join(found) if found
                    else 'no LLM action server (%s) is running' % ACTION_TYPE))
            action = found[0]
            print('LLM action server:', action)
        client = ActionClient(node, ChatLlmRecognition, action)
        if not client.wait_for_server(timeout_sec=timeout):
            raise RuntimeError('no %r action server (%s): start an LLM server, or pass --plan' % (action, ACTION_TYPE))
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


def ask_llm(prompt, llm, model):
    """Ask whatever --llm names: a URL is an OpenAI-compatible endpoint, anything else an action server."""
    if llm.startswith(('http://', 'https://')):
        return gpsr.ask_http(prompt, llm, model, os.environ.get('LLM_API_KEY', ''))
    return ask_action(prompt, llm, model)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--base-world', '--world', dest='base_world', required=True,
                    help='world layout the task is for (a name of config/worlds)')
    ap.add_argument('--name', help='name of the task to write (config/tasks/<name>.yaml)')
    ap.add_argument('--output', help='task file to write instead of config/tasks/<name>.yaml')
    ap.add_argument('--command', help='the task command (default: one from the RoboCup@Home CommandGenerator)')
    ap.add_argument('--category', default='', choices=['', 'people', 'objects'],
                    help='kind of generated command: any, without manipulation, with manipulation')
    ap.add_argument('--seed', type=int, help='the same command and placement again')
    ap.add_argument('--plan', help='JSON file with the plan, instead of asking an LLM')
    ap.add_argument('--llm', default='', help='the LLM to ask: a ChatLlmRecognition action name, or the URL of an '
                    'OpenAI-compatible endpoint (.../v1/chat/completions); default: the running action server')
    ap.add_argument('--llm-model', default='', help='model name the LLM server is asked for (needed with an LLM)')
    ap.add_argument('--person-model', default=gpsr.PERSON_MODEL, help='model uri of the people placed')
    ap.add_argument('--print-prompt', action='store_true', help='print the LLM prompt and stop')
    args = ap.parse_args(argv)
    if not layout.exists(args.base_world):
        ap.error('--base-world %s is not a world layout (%s)' % (args.base_world, ', '.join(layout.names())))
    if not args.print_prompt and not (args.name or args.output):
        ap.error('give --name or --output')
    output = Path(args.output) if args.output else spec.TASKS_DIR / (str(args.name) + '.yaml')
    if not args.print_prompt and not args.output and output.exists():
        ap.error('%s is already a task (%s)' % (args.name, output))

    know = gpsr.knowledge(args.base_world)
    command = args.command or gpsr.generate_command(know, args.category, args.seed)
    print('command:', command)
    prompt = gpsr.build_prompt(command, know)
    if args.print_prompt:
        print(prompt)
        return 0
    if not args.plan and not args.llm_model:
        ap.error('give --llm-model (the model the LLM server should use), or --plan')
    answer = Path(args.plan).read_text() if args.plan else ask_llm(prompt, args.llm, args.llm_model)
    plan = gpsr.parse_plan(answer, know, command)
    print('plan:', plan)

    world_sdf = gz_world_file(args.base_world) if plan['human_spawns'] else None
    try:
        models = gpsr.plan_models(plan, args.base_world, know, args.seed, args.person_model, world_sdf)
    finally:
        if world_sdf:
            os.unlink(world_sdf)
    output.parent.mkdir(parents=True, exist_ok=True)
    world = layout.resolve(args.base_world).stem
    output.write_text(placement.task_text(world, models, 'GPSR command: %s' % command.replace('\n', ' ')))
    print('wrote %s (%d models); launch it: ros2 launch sobits_sim_worlds world.launch.py world:=%s task:=%s'
          % (output, len(models), world, output.stem if not args.output else output.resolve()))
    return 0


if __name__ == '__main__':
    sys.exit(main())
