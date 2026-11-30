"""
OpenAI 兼容语音客户端 — 支持 Whisper ASR 和 TTS 语音合成
"""

from typing import Optional

from ...common import log


class OpenAISpeechClient:
    """OpenAI 兼容语音客户端"""

    def __init__(self, api_key: str, base_url: str = "https://api.openai.com/v1",
                 timeout: int = 60):
        self.api_key = api_key
        self.base_url = base_url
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

    def transcribe(self, audio_file: str, language: str = "zh") -> str:
        client = self._get_client()

        try:
            with open(audio_file, "rb") as f:
                response = client.audio.transcriptions.create(
                    model="whisper-1",
                    file=f,
                    language=language,
                )
            result = response.text
            log("ai", "INFO", f"ASR 识别完成，长度={len(result)}")
            return result
        except Exception as e:
            log("ai", "ERROR", f"ASR 识别失败: {e}")
            return ""

    def transcribe_from_bytes(self, audio_bytes: bytes, format: str = "wav",
                              language: str = "zh") -> str:
        import io
        client = self._get_client()

        try:
            audio_file = io.BytesIO(audio_bytes)
            audio_file.name = f"audio.{format}"

            response = client.audio.transcriptions.create(
                model="whisper-1",
                file=audio_file,
                language=language,
            )
            result = response.text
            log("ai", "INFO", f"ASR 字节流识别完成，长度={len(result)}")
            return result
        except Exception as e:
            log("ai", "ERROR", f"ASR 字节流识别失败: {e}")
            return ""

    def synthesize(self, text: str, voice: str = "alloy",
                   output_format: str = "mp3") -> bytes:
        client = self._get_client()

        try:
            response = client.audio.speech.create(
                model="tts-1",
                voice=voice,
                input=text,
                response_format=output_format,
            )
            audio_bytes = response.read()
            log("ai", "INFO", f"TTS 合成完成，音频大小={len(audio_bytes)} bytes")
            return audio_bytes
        except Exception as e:
            log("ai", "ERROR", f"TTS 合成失败: {e}")
            return b""

    def synthesize_to_file(self, text: str, output_file: str,
                           voice: str = "alloy") -> bool:
        try:
            audio_bytes = self.synthesize(text, voice)
            if not audio_bytes:
                return False

            with open(output_file, "wb") as f:
                f.write(audio_bytes)
            log("ai", "INFO", f"TTS 合成到文件: {output_file}")
            return True
        except Exception as e:
            log("ai", "ERROR", f"TTS 合成到文件失败: {e}")
            return False

    def is_available(self) -> bool:
        return bool(self.api_key)
