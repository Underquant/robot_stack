"""
OpenAI 兼容视觉客户端 — 支持 GPT-4V 图像理解和 OCR
"""

from typing import Optional

from ...common import log


class OpenAIVisionClient:
    """OpenAI 兼容视觉客户端"""

    def __init__(self, api_key: str, base_url: str = "https://api.openai.com/v1",
                 model: str = "gpt-4o", timeout: int = 60):
        self.api_key = api_key
        self.base_url = base_url
        self.model = model
        self.timeout = timeout
        self._client = None

    def _get_client(self):
        if self._client is None:
            try:
                import openai
                self._client = openai.OpenAI(
                    api_key=self.api_key,
                    base_url=self.base_url,
                    timeout=self.timeout,
                )
            except ImportError:
                log("ai", "ERROR", "openai SDK 未安装，请执行: pip install openai")
                raise
        return self._client

    def _image_to_base64(self, image_file: str) -> str:
        import base64
        with open(image_file, "rb") as f:
            return base64.b64encode(f.read()).decode("utf-8")

    def describe(self, image_file: str, prompt: str = "") -> str:
        client = self._get_client()
        base64_image = self._image_to_base64(image_file)

        try:
            messages = [
                {
                    "role": "user",
                    "content": [
                        {
                            "type": "text",
                            "text": prompt or "请详细描述这张图片的内容",
                        },
                        {
                            "type": "image_url",
                            "image_url": {"url": f"data:image/jpeg;base64,{base64_image}"},
                        },
                    ],
                }
            ]

            response = client.chat.completions.create(
                model=self.model,
                messages=messages,
                max_tokens=1024,
            )

            result = response.choices[0].message.content
            log("ai", "INFO", f"图像理解完成，长度={len(result)}")
            return result
        except Exception as e:
            log("ai", "ERROR", f"图像理解失败: {e}")
            return ""

    def describe_from_bytes(self, image_bytes: bytes, format: str = "png",
                            prompt: str = "") -> str:
        import base64
        client = self._get_client()

        base64_image = base64.b64encode(image_bytes).decode("utf-8")

        try:
            messages = [
                {
                    "role": "user",
                    "content": [
                        {
                            "type": "text",
                            "text": prompt or "请详细描述这张图片的内容",
                        },
                        {
                            "type": "image_url",
                            "image_url": {"url": f"data:image/{format};base64,{base64_image}"},
                        },
                    ],
                }
            ]

            response = client.chat.completions.create(
                model=self.model,
                messages=messages,
                max_tokens=1024,
            )

            result = response.choices[0].message.content
            log("ai", "INFO", f"图像字节流理解完成，长度={len(result)}")
            return result
        except Exception as e:
            log("ai", "ERROR", f"图像字节流理解失败: {e}")
            return ""

    def ocr(self, image_file: str) -> str:
        return self.describe(image_file, "请识别图片中的所有文字，只返回文字内容，不要其他描述")

    def ocr_from_bytes(self, image_bytes: bytes, format: str = "png") -> str:
        return self.describe_from_bytes(
            image_bytes, format,
            "请识别图片中的所有文字，只返回文字内容，不要其他描述"
        )

    def is_available(self) -> bool:
        return bool(self.api_key)
