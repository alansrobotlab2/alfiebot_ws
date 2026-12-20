"""
alfie_chat — the voice-to-voice conversation stack only.

Brings up just the speech pipeline (no micro-ROS drivers, cameras, or Foxglove):

  mic capture -> ASR -> agent -> LLM (Qwen4 35B-A3B) -> TTS -> reSpeaker
  + DOA / LED conversational feedback

Use this for developing or demoing the conversation loop on its own. The full
robot bring-up (alfie_bringup.py) launches these same nodes alongside everything
else.
"""
from launch import LaunchDescription
from launch_ros.actions import Node

from alfie_bringup.gpu_priority import gpu_priority_env


def voice_node(package, executable, name, parameters=None, gpu_tier=None):
    return Node(
        package=package,
        namespace='alfie',
        executable=executable,
        name=name,
        parameters=parameters or [],
        # GPU share while other models are busy (alfie_bringup/gpu_priority.py).
        additional_env=gpu_priority_env(gpu_tier) if gpu_tier else None,
        output='screen',
        emulate_tty=True,
        sigterm_timeout='5',
        sigkill_timeout='10',
        respawn=True,
    )


def generate_launch_description():
    return LaunchDescription([
        # Local LLM server (custom mlc_llm build, Qwen4 35B-A3B). Takes ~30 s to
        # load; publishes /alfie/llm/ready when the endpoint is up.
        # Prefix-cache settings: a turn continues the previous turn's cached
        # sequence (by fork, so a barge-in does not destroy it). Pairs with the
        # agent's faithful_history / warm_episode below; set all four together.
        voice_node('alfie_llm', 'mlc_llm_serve_node', 'mlc_llm_node',
                   # max_history_size 4 needs the agent's pin_prefix_only below
                   # (see bringup_agent.launch.py, also for recycling 2); change
                   # the two together.
                   parameters=[{'prefix_cache_recycling_seqs': 2,
                                'fork_recycled': True,
                                'tokenize_cache': True,
                                'reuse_input_buffers': True,
                                'max_history_size': 4}],
                   gpu_tier='llm'),

        # Audio capture + reSpeaker USB control (DOA / LEDs) + LED behaviour.
        voice_node('alfie_mic', 'audio_publisher', 'audio_publisher_node'),
        voice_node('alfie_mic', 'respeaker_control', 'respeaker_control_node'),
        voice_node('alfie_mic', 'led_behavior', 'led_behavior_node'),

        # ASR (Parakeet + Silero VAD) -> asrresult.
        voice_node('alfie_asr', 'parakeet_asr_node', 'asr_node'),

        # Wake word (openWakeWord) -> wake (opens conversation window) + barge_in.
        voice_node('alfie_wakeword', 'wakeword_node', 'wakeword_node'),

        # TTS (Piper -> reSpeaker) + speaking/level for the LED pulse.
        voice_node('alfie_tts', 'alfietts', 'tts_node', gpu_tier='tts'),

        # Conversation bridge: asrresult -> LLM -> speechrequest.
        voice_node('alfie_agent', 'agent_node', 'agent_node',
                   parameters=[{'faithful_history': True,
                                'warm_episode': True,
                                'pin_prefix_only': True}]),
    ])
