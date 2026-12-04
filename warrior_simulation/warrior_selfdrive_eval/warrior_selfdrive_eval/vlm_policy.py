"""Example zero-shot VLM driver for agent_node, over an OpenAI-compatible API.

Works with any server exposing POST {base_url}/chat/completions with image
inputs (vLLM, SGLang, Ollama, LM Studio, hosted APIs). Example:

    ros2 run warrior_selfdrive_eval agent --ros-args \\
      -p policy:=warrior_selfdrive_eval.vlm_policy:VLMPolicy \\
      -p policy_params:='{"base_url": "http://localhost:8000/v1",
                          "model": "Qwen/Qwen2.5-VL-7B-Instruct"}'

The API key, if any, is read from the environment variable named by
`api_key_env` (default OPENAI_API_KEY). Each call sends the newest frame of
every camera plus the instruction and asks for one JSON action that is held
until the next call. A starting point, not a tuned driver.
"""

import base64
import io
import json
import os
import re
import urllib.request

from PIL import Image

SYSTEM = """You drive a small holonomic (swerve) ground robot in the IGVC Self Drive \
course: two-lane roads with white edge lines and a dashed yellow centre line; \
traffic keeps right. Images: 'camera' looks down at the road just ahead (lanes), \
'front_camera' looks straight ahead (signs, pedestrians, obstacles).
Reply with ONLY a JSON object:
{"vx": m/s forward (-1..1), "vy": m/s to the left (-0.8..0.8), "wz": rad/s counterclockwise \
(-1.5..1.5), "answer": null or text when the task asks you to report something, \
"reason": short}
The command is held for about one second until you are asked again. To stop, send zeros."""


def encode(image, width):
    pil = Image.fromarray(image)
    if pil.width > width:
        pil = pil.resize((width, round(pil.height * width / pil.width)))
    buffer = io.BytesIO()
    pil.save(buffer, format='JPEG', quality=85)
    return 'data:image/jpeg;base64,' + base64.b64encode(buffer.getvalue()).decode()


class VLMPolicy:
    def __init__(self, base_url='http://localhost:8000/v1', model='', api_key_env='OPENAI_API_KEY',
                 max_tokens=200, image_width=512, temperature=0.0, timeout=30.0):
        self.url = base_url.rstrip('/') + '/chat/completions'
        self.model, self.max_tokens = model, max_tokens
        self.width, self.temperature, self.timeout = image_width, temperature, timeout
        self.key = os.environ.get(api_key_env, '')
        self.instruction, self.history = '', []

    def reset(self, instruction):
        self.instruction, self.history = instruction, []

    def act(self, obs):
        status = obs['status']
        content = [{'type': 'text', 'text': (
            f'Task: {self.instruction}\n'
            f'Elapsed {status.get("elapsed", 0):.0f} s. '
            f'Awaiting an answer: {status.get("awaiting_answer")}. '
            f'Sign phase: {status.get("phase")}. '
            f'Your last actions: {self.history[-3:]}')}]
        for name, image in sorted(obs['images'].items()):
            content += [{'type': 'text', 'text': f'{name}:'},
                        {'type': 'image_url', 'image_url': {'url': encode(image, self.width)}}]
        body = dict(model=self.model, max_tokens=self.max_tokens, temperature=self.temperature,
                    messages=[{'role': 'system', 'content': SYSTEM},
                              {'role': 'user', 'content': content}])
        request = urllib.request.Request(self.url, json.dumps(body).encode(), method='POST',
                                         headers={'Content-Type': 'application/json',
                                                  **({'Authorization': f'Bearer {self.key}'}
                                                     if self.key else {})})
        with urllib.request.urlopen(request, timeout=self.timeout) as reply:
            text = json.loads(reply.read())['choices'][0]['message']['content']
        match = re.search(r'\{.*\}', text, re.S)
        action = json.loads(match.group(0)) if match else {}
        self.history.append({k: action.get(k) for k in ('vx', 'vy', 'wz', 'answer')})
        return action
