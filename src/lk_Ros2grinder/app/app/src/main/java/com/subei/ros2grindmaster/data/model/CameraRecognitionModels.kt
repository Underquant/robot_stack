package com.subei.ros2grindmaster.data.model

import com.google.gson.annotations.SerializedName

data class CameraRecognitionResponse(
    val status: String = "",
    val data: CameraRecognitionData? = null,
)

data class CameraRecognitionData(
    val items: List<CameraRecognitionItem> = emptyList(),
    @SerializedName("updated_at") val updatedAt: Double = 0.0,
    val error: String = "",
    @SerializedName("model_download") val modelDownload: CameraModelDownloadData =
        CameraModelDownloadData(),
)

data class CameraModelDownloadData(
    val active: Boolean = false,
    val current: String = "",
    val completed: Int = 0,
    val total: Int = 0,
    @SerializedName("received_bytes") val receivedBytes: Long = 0,
    @SerializedName("total_bytes") val totalBytes: Long = 0,
    val percent: Int = 0,
)

data class CameraRecognitionItem(
    val kind: String = "",
    val text: String = "",
    val left: Int = 0,
    val top: Int = 0,
    val right: Int = 0,
    val bottom: Int = 0,
)

data class CameraSettingsResponse(
    val status: String = "",
    val data: CameraSettingsData? = null,
)

data class CameraSettingsData(
    val recognition: CameraRecognitionSwitches = CameraRecognitionSwitches(),
    val models: List<CameraModelInfo> = emptyList(),
    @SerializedName("available_classes") val availableClasses: List<CameraClassInfo> = emptyList(),
    @SerializedName("model_profiles") val modelProfiles: List<CameraModelProfileInfo> = emptyList(),
    @SerializedName("recognition_types") val recognitionTypes: List<CameraRecognitionTypeInfo> = emptyList(),
    val downloading: Boolean = false,
    val error: String = "",
    @SerializedName("runtime_error") val runtimeError: String = "",
)

data class CameraRecognitionSwitches(
    @SerializedName("ocr_enabled") val ocrEnabled: Boolean = true,
    @SerializedName("codes_enabled") val codesEnabled: Boolean = true,
    @SerializedName("objects_enabled") val objectsEnabled: Boolean = true,
    @SerializedName("distance_enabled") val distanceEnabled: Boolean = true,
    @SerializedName("model_profile") val modelProfile: String = "coco80",
    @SerializedName("recognition_type") val recognitionType: String = "detect_distance",
    @SerializedName("object_classes") val objectClasses: List<String> = emptyList(),
    @SerializedName("confidence_threshold") val confidenceThreshold: Float = 0.55f,
    @SerializedName("recognition_interval_s") val recognitionIntervalSeconds: Float = 2f,
    @SerializedName("ocr_confidence") val ocrConfidence: Float = 65f,
)

data class CameraClassInfo(
    val key: String = "",
    val label: String = "",
)

data class CameraModelProfileInfo(
    val key: String = "",
    val label: String = "",
    val classes: List<CameraClassInfo> = emptyList(),
)

data class CameraRecognitionTypeInfo(
    val key: String = "",
    val label: String = "",
)

data class CameraModelInfo(
    val key: String = "",
    val label: String = "",
    val file: String = "",
    val present: Boolean = false,
    val size: Long = 0,
    @SerializedName("expected_bytes") val expectedBytes: Long = 0,
    val url: String = "",
)
