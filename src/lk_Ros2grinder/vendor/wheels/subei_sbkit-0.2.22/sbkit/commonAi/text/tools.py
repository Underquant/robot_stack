"""
文本工具函数实现 — 摘要、翻译、情感分析
"""

from typing import Optional

from ...common import log
from ..llm import get_llm_client


def util_summarize(text: str, max_length: int = 300, language: str = "zh") -> str:
    """
    文本摘要

    Args:
        text:       原始文本
        max_length: 摘要最大长度
        language:   输出语言（zh/en）

    Returns:
        str: 摘要内容
    """
    if not text:
        return ""

    default_prompt = f"Summarize the following text in English, within {max_length} words:\n\n{text}"
    prompt = {
        "zh": f"请用中文概括以下文本，控制在 {max_length} 字以内：\n\n{text}",
        "en": default_prompt,
    }.get(language, default_prompt)

    try:
        client = get_llm_client()
        if not client.is_available():
            log("ai", "WARN", "LLM 客户端不可用，返回原文本")
            return text[:max_length] + "..."

        response = client.chat_completion(prompt, temperature=0.3)
        log("ai", "INFO", f"摘要完成，原长={len(text)}，摘要={len(response)}")
        return response
    except Exception as e:
        log("ai", "ERROR", f"摘要失败: {e}")
        return text[:max_length] + "..."


def util_translate(text: str, target_language: str = "zh") -> str:
    """
    文本翻译

    Args:
        text:             原始文本
        target_language:  目标语言（zh/en/ja/ko/fr/de 等）

    Returns:
        str: 翻译结果
    """
    if not text:
        return ""

    lang_map = {
        "zh": "中文",
        "en": "English",
        "ja": "日语",
        "ko": "韩语",
        "fr": "法语",
        "de": "德语",
        "es": "西班牙语",
        "ru": "俄语",
    }
    target_name = lang_map.get(target_language, target_language)

    prompt = f"请将以下文本翻译成{target_name}，保持原意：\n\n{text}"

    try:
        client = get_llm_client()
        if not client.is_available():
            log("ai", "WARN", "LLM 客户端不可用，返回原文本")
            return text

        response = client.chat_completion(prompt, temperature=0.1)
        log("ai", "INFO", f"翻译完成，目标语言={target_name}")
        return response
    except Exception as e:
        log("ai", "ERROR", f"翻译失败: {e}")
        return text


def util_sentiment(text: str) -> dict:
    """
    情感分析

    Args:
        text: 待分析文本

    Returns:
        dict: {"sentiment": "positive/neutral/negative", "confidence": 0-1, "reason": "..."}
    """
    if not text:
        return {"sentiment": "neutral", "confidence": 0.0, "reason": ""}

    prompt = """分析以下文本的情感倾向，输出 JSON 格式：
{"sentiment": "positive/neutral/negative", "confidence": 0-1, "reason": "简短理由"}

文本：
""" + text

    try:
        client = get_llm_client()
        if not client.is_available():
            log("ai", "WARN", "LLM 客户端不可用")
            return {"sentiment": "neutral", "confidence": 0.0, "reason": "LLM 不可用"}

        response = client.chat_completion(prompt, temperature=0.1)

        import json
        try:
            result = json.loads(response)
            return {
                "sentiment": result.get("sentiment", "neutral"),
                "confidence": result.get("confidence", 0.0),
                "reason": result.get("reason", ""),
            }
        except (json.JSONDecodeError, TypeError):
            log("ai", "WARN", f"情感分析结果解析失败: {response}")
            return {"sentiment": "neutral", "confidence": 0.5, "reason": response}
    except Exception as e:
        log("ai", "ERROR", f"情感分析失败: {e}")
        return {"sentiment": "neutral", "confidence": 0.0, "reason": str(e)}
