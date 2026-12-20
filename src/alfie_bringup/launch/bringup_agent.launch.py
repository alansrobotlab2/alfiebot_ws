"""Bringup group "agent": the talking agent. MLC LLM server (~25 GB of GPU
memory), agent_node, and the ASR and wakeword nodes that only feed it.
Stopping it leaves ~27 GB free for depth/nav/GR00T work.

The LLM and the agent share this group on purpose: restarting agent_node
without mlc_llm_node can wedge the engine with a pinned prompt, so they are
restarted together.

Runs as the alfie@agent user service (systemd/README.md); alfie_bringup.py
includes it unless launch_agent:=false.
"""
from launch import LaunchDescription
from launch_ros.actions import Node

from alfie_bringup import agent_settings
from alfie_bringup.gpu_priority import gpu_priority_env

# The LLM can see: `look` hands it the camera picture as well as the detector's
# list. False serves the text-only build, ~0.9 GB less GPU memory. Either way
# `alfie restart agent` applies it (alfie_llm README "Vision").
VISION = True
LLM_DIR = 'dist/qwen4-35B-A3B-q4f16_1-dt' + ('-vl' if VISION else '')


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='alfie_asr',
            namespace='alfie',
            executable='parakeet_asr_node',
            name='asr_node',
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',  # Wait 5 seconds for graceful shutdown
            sigkill_timeout='10',  # Force kill after 10 seconds
            respawn=True
        ),

        Node(
            package='alfie_wakeword',
            namespace='alfie',
            executable='wakeword_node',
            name='wakeword_node',
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',  # Wait 5 seconds for graceful shutdown
            sigkill_timeout='10',  # Force kill after 10 seconds
            respawn=True
        ),

        Node(
            package='alfie_llm',
            namespace='alfie',
            executable='mlc_llm_serve_node',
            name='mlc_llm_node',
            # Prefix-cache settings: a turn continues the previous turn's cached
            # sequence (by fork, so a barge-in does not destroy it). Pairs with
            # the agent's faithful_history / warm_episode; set all four together.
            # max_history_size 4 (default 16) saves 2.4 GB of GPU memory and is
            # ONLY valid with the agent's pin_prefix_only below: with the old
            # [system, 'hi'] pin, anything under 14 silently sends the first
            # turn of every conversation cold. Change the two together.
            # recycling 2: after he is cut off while speaking, the history holds
            # only what was heard of the reply, so the last sequence no longer
            # matches; the one before it does. Worked out from the logs of
            # 12-10..12-16: first token of the next turn ~0.55 s, 1.4 s with 1.
            # Costs ~250 MB, and needs an mlc-llm engine built 2026-12-17 or later:
            # older ones evict the wrong one of the two and gain nothing.
            parameters=[{'model': LLM_DIR,
                         'model_lib': f'{LLM_DIR}/lib.so',
                         'prefix_cache_recycling_seqs': 2,
                         'fork_recycled': True,
                         'tokenize_cache': True,
                         'reuse_input_buffers': True,
                         'max_history_size': 4}],
            # GPU share while other models are busy (alfie_bringup/gpu_priority.py).
            # The node starts the server as a child, which inherits this.
            additional_env=gpu_priority_env('llm'),
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',  # Wait 5 seconds for graceful shutdown
            sigkill_timeout='10',  # Force kill after 10 seconds
            respawn=True,
            # The node now exits when the server dies or hangs (see its _fail()),
            # so respawn is live for the LLM. Delay it: a broken model/lib config
            # fails only AFTER an ~18 GB load, and back-to-back reloads thrash the
            # GPU instead of leaving the log readable.
            respawn_delay=10.0
        ),

        Node(
            package='alfie_agent',
            namespace='alfie',
            executable='agent_node',
            name='agent_node',
            # Whose facts a first-person question ("what's my...") loads.
            parameters=[{'primary_user': 'Alan',
                         'faithful_history': True,
                         'warm_episode': True,
                         # Pairs with the LLM's max_history_size above.
                         'pin_prefix_only': True,
                         # Pairs with the LLM's model above.
                         'llm_vision': VISION,
                         # ~/.alfie_agent/settings.yaml: weather location, where
                         # messages go, lloyd (private, so not in git).
                         **agent_settings.load()}],
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',  # Wait 5 seconds for graceful shutdown
            sigkill_timeout='10',  # Force kill after 10 seconds
            respawn=True
        ),
    ])
