import io
import json
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

import sounddevice as sd
from scipy.io.wavfile import write as wav_write
from google import genai
from google.genai import types

SAMPLE_RATE = 16000
DURATION_SEC = 4

SYSTEM_PROMPT = """
You are a robot voice command interpreter.
Listen to the audio in ANY language and convert the user's intent into a single JSON object.

Allowed actions:
- "forward": move forward (linear_x: 0.15 to 0.22, angular_z: 0.0)
- "backward": move backward (linear_x: -0.22 to -0.15, angular_z: 0.0)
- "turn_left": rotate left (linear_x: 0.0, angular_z: 0.5 to 1.0)
- "turn_right": rotate right (linear_x: 0.0, angular_z: -1.0 to -0.5)
- "stop": stop immediately (linear_x: 0.0, angular_z: 0.0, duration_sec: 0.0)
- "unknown": if unclear or not a movement command (all 0.0)

Return ONLY valid JSON with these exact keys:
{
  "transcript": "<what the user said>",
  "action": "<one of the allowed actions>",
  "linear_x": <float>,
  "angular_z": <float>,
  "duration_sec": <float between 0.0 and 5.0>
}
"""


class VoiceCommandNode(Node):
    def __init__(self):
        super().__init__('voice_command_node')
        self.publisher_ = self.create_publisher(String, '/voice/action_json', 10)
        self.client = genai.Client()
        self.get_logger().info('VoiceCommandNode ready. Press Enter in this terminal to speak.')

        # Run blocking input/recording in a background thread so rclpy.spin() stays responsive
        self._thread = threading.Thread(target=self._listen_loop, daemon=True)
        self._thread.start()

    def _record_wav_bytes(self) -> bytes:
        input('\n[Press Enter to record 4s command...] ')
        self.get_logger().info('Recording...')
        audio = sd.rec(
            int(DURATION_SEC * SAMPLE_RATE),
            samplerate=SAMPLE_RATE,
            channels=1,
            dtype='int16',
        )
        sd.wait()
        buf = io.BytesIO()
        wav_write(buf, SAMPLE_RATE, audio)
        return buf.getvalue()

    def _listen_loop(self):
        while rclpy.ok():
            try:
                wav_bytes = self._record_wav_bytes()
                self.get_logger().info('Sending audio to Gemini...')
                response = self.client.models.generate_content(
                    model='gemini-2.5-flash',
                    contents=[
                        types.Part.from_bytes(data=wav_bytes, mime_type='audio/wav'),
                        SYSTEM_PROMPT,
                    ],
                    config=types.GenerateContentConfig(
                        response_mime_type='application/json',
                    ),
                )
                data = json.loads(response.text)
                msg = String()
                msg.data = json.dumps(data, ensure_ascii=False)
                self.publisher_.publish(msg)
                self.get_logger().info(
                    f"Heard: '{data.get('transcript')}' -> Action: {data.get('action')}"
                )
            except EOFError:
                break
            except Exception as e:
                self.get_logger().error(f'Voice processing failed: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = VoiceCommandNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()