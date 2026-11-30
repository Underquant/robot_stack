package com.subei.ros2grindmaster.ui.fragment

import android.Manifest
import android.content.ContentValues
import android.content.pm.PackageManager
import android.graphics.Bitmap
import android.graphics.BitmapFactory
import android.media.MediaScannerConnection
import android.os.Build
import android.os.Bundle
import android.os.Environment
import android.os.SystemClock
import android.provider.MediaStore
import android.view.LayoutInflater
import android.view.View
import android.view.ViewGroup
import android.widget.ImageView
import androidx.activity.result.contract.ActivityResultContracts
import androidx.core.content.ContextCompat
import androidx.lifecycle.lifecycleScope
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseFragment
import com.subei.ros2grindmaster.data.model.CameraRecognitionData
import com.subei.ros2grindmaster.databinding.FragmentCameraBinding
import com.subei.ros2grindmaster.network.api.ApiResult
import com.subei.ros2grindmaster.ui.dialog.CameraModelSettingsDialog
import com.subei.ros2grindmaster.widget.manager.RobotManager
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.delay
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import java.io.File
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

/**
 * 后台摄像头实时监控。
 *
 * App 不直接占用本机 USB 摄像头；后台统一采集并以带认证的 JPEG 快照接口
 * 提供给本页。页面可见时约 8 FPS 拉取最新帧，隐藏、退后台或暂停时立即停止请求。
 */
class CameraFragment : BaseFragment() {

    private var _binding: FragmentCameraBinding? = null
    private val binding get() = _binding!!

    private var frameJob: Job? = null
    private var userPaused = false
    private var consecutiveFailures = 0
    private var fpsWindowStart = 0L
    private var fpsFrameCount = 0
    private var latestJpeg: ByteArray? = null
    private var useFillScale = true
    private var pendingPhotoSave = false
    private var focusJob: Job? = null
    private var recognitionJob: Job? = null
    private val storagePermissionLauncher = registerForActivityResult(
        ActivityResultContracts.RequestPermission()
    ) { granted ->
        if (granted && pendingPhotoSave) saveLatestPhoto()
        else if (!granted) toast(getString(R.string.camera_photo_permission))
        pendingPhotoSave = false
    }

    override fun onCreateView(
        inflater: LayoutInflater,
        container: ViewGroup?,
        savedInstanceState: Bundle?
    ): View {
        _binding = FragmentCameraBinding.inflate(inflater, container, false)
        return binding.root
    }

    override fun onViewCreated(view: View, savedInstanceState: Bundle?) {
        super.onViewCreated(view, savedInstanceState)
        binding.btnCameraPause.setOnClickListener {
            if (frameJob?.isActive == true) {
                userPaused = true
                stopStreaming()
                renderPaused()
            } else {
                userPaused = false
                startStreaming()
            }
        }
        binding.btnCameraRetry.setOnClickListener {
            userPaused = false
            consecutiveFailures = 0
            clearFrame()
            startStreaming(force = true)
        }
        binding.btnCameraPhoto.setOnClickListener { takeSnapshot() }
        binding.btnCameraFocus.setOnClickListener { triggerFocus() }
        binding.btnCameraScale.setOnClickListener { toggleScaleMode() }
        binding.btnCameraModels.setOnClickListener { showModelSettings() }
        startRecognitionPolling()
        startStreaming()
    }

    override fun onResume() {
        super.onResume()
        if (!isHidden) {
            if (!userPaused) startStreaming()
            startRecognitionPolling()
        }
    }

    override fun onPause() {
        stopStreaming()
        stopRecognitionPolling()
        super.onPause()
    }

    override fun onHiddenChanged(hidden: Boolean) {
        super.onHiddenChanged(hidden)
        if (hidden) {
            stopStreaming()
            stopRecognitionPolling()
        } else if (!userPaused) {
            startStreaming()
            startRecognitionPolling()
        } else {
            startRecognitionPolling()
        }
    }

    private fun startStreaming(force: Boolean = false) {
        if (_binding == null || isHidden) return
        if (!force && frameJob?.isActive == true) return
        if (force) stopStreaming()

        consecutiveFailures = 0
        if (binding.ivCamera.drawable == null) {
            binding.tvCameraError.setText(R.string.camera_connecting)
            binding.tvCameraError.visibility = View.VISIBLE
            binding.progressCamera.visibility = View.VISIBLE
        }
        binding.btnCameraPause.setText(R.string.camera_pause)
        binding.tvCameraState.setText(R.string.camera_status_waiting)
        binding.dotCameraStatus.setBackgroundResource(R.drawable.bg_conn_dot_off)

        frameJob = viewLifecycleOwner.lifecycleScope.launch {
            while (isActive) {
                val loopStarted = SystemClock.elapsedRealtime()
                val api = RobotManager.apiClient
                if (api == null) {
                    onFrameFailure("机器人连接未就绪")
                } else {
                    when (val result = api.fetchCameraSnapshot()) {
                        is ApiResult.Success -> {
                            val bytes = result.data
                            val bitmap = if (bytes.isEmpty()) {
                                null
                            } else {
                                withContext(Dispatchers.Default) {
                                    BitmapFactory.decodeByteArray(bytes, 0, bytes.size)
                                }
                            }
                            if (bitmap == null) {
                                onFrameFailure("摄像头画面解码失败")
                            } else {
                                consecutiveFailures = 0
                                latestJpeg = bytes
                                renderFrame(bitmap)
                            }
                        }
                        is ApiResult.Error -> onFrameFailure(result.message)
                    }
                }

                val elapsed = SystemClock.elapsedRealtime() - loopStarted
                val waitMs = if (consecutiveFailures > 0) {
                    FAILURE_RETRY_MS
                } else {
                    (FRAME_INTERVAL_MS - elapsed).coerceAtLeast(MIN_FRAME_GAP_MS)
                }
                delay(waitMs)
            }
        }
    }

    private fun stopStreaming() {
        frameJob?.cancel()
        frameJob = null
    }

    private fun startRecognitionPolling() {
        if (recognitionJob?.isActive == true || isHidden) return
        recognitionJob = viewLifecycleOwner.lifecycleScope.launch {
            while (isActive) {
                val api = RobotManager.apiClient
                if (api != null) {
                    when (val result = api.fetchCameraRecognition()) {
                        is ApiResult.Success -> renderRecognition(result.data)
                        is ApiResult.Error -> Unit
                    }
                }
                delay(RECOGNITION_POLL_MS)
            }
        }
    }

    private fun stopRecognitionPolling() {
        recognitionJob?.cancel()
        recognitionJob = null
    }

    private fun renderRecognition(data: CameraRecognitionData) {
        if (_binding == null) return
        binding.recognitionOverlay.submit(data.items)
        val download = data.modelDownload
        binding.progressModelDownload.visibility =
            if (download.active) View.VISIBLE else View.GONE
        if (download.active) {
            binding.progressModelDownload.progress = download.percent.coerceIn(0, 100)
            binding.tvRecognitionSummary.visibility = View.VISIBLE
            binding.tvRecognitionSummary.text = getString(
                R.string.camera_models_downloading_progress,
                download.current.ifBlank { "AI" },
                download.percent.coerceIn(0, 100),
            )
        } else when {
            data.error.isNotBlank() -> {
                binding.tvRecognitionSummary.visibility = View.VISIBLE
                binding.tvRecognitionSummary.text = getString(
                    R.string.camera_recognition_error,
                    data.error,
                )
            }
            data.items.isNotEmpty() -> {
                binding.tvRecognitionSummary.visibility = View.VISIBLE
                binding.tvRecognitionSummary.text = getString(
                    R.string.camera_recognition_compact,
                    data.items.size,
                    data.items.first().text,
                )
            }
            else -> binding.tvRecognitionSummary.visibility = View.GONE
        }
    }

    private fun renderFrame(bitmap: Bitmap) {
        if (_binding == null) {
            bitmap.recycle()
            return
        }
        val old = binding.ivCamera.tag as? Bitmap
        binding.ivCamera.setImageBitmap(bitmap)
        binding.ivCamera.tag = bitmap
        if (old !== bitmap && old?.isRecycled == false) old.recycle()

        binding.progressCamera.visibility = View.GONE
        binding.tvCameraError.visibility = View.GONE
        binding.tvCameraState.text = getString(
            R.string.camera_status_live,
            bitmap.width,
            bitmap.height,
            currentFps(),
        )
        binding.dotCameraStatus.setBackgroundResource(R.drawable.bg_conn_dot_on)
        binding.recognitionOverlay.setFrameSize(bitmap.width, bitmap.height)
        binding.recognitionOverlay.setFillMode(useFillScale)
    }

    private fun currentFps(): Int {
        val now = SystemClock.elapsedRealtime()
        if (fpsWindowStart == 0L) {
            fpsWindowStart = now
            fpsFrameCount = 0
        }
        fpsFrameCount++
        val elapsed = now - fpsWindowStart
        if (elapsed >= 1000L) {
            val measured = (fpsFrameCount * 1000L / elapsed).toInt().coerceAtLeast(1)
            fpsWindowStart = now
            fpsFrameCount = 0
            return measured
        }
        return 12
    }

    private fun onFrameFailure(message: String) {
        if (_binding == null) return
        consecutiveFailures++
        if (consecutiveFailures < FAILURE_DISPLAY_THRESHOLD) return
        binding.progressCamera.visibility = View.GONE
        binding.tvCameraState.setText(R.string.camera_status_retrying)
        binding.dotCameraStatus.setBackgroundResource(R.drawable.bg_conn_dot_off)
        if (binding.ivCamera.drawable == null) {
            binding.tvCameraError.text = message.ifBlank {
                getString(R.string.camera_unavailable)
            }
            binding.tvCameraError.visibility = View.VISIBLE
        }
    }

    private fun renderPaused() {
        binding.btnCameraPause.setText(R.string.camera_resume)
        binding.tvCameraState.setText(R.string.camera_status_paused)
        binding.dotCameraStatus.setBackgroundResource(R.drawable.bg_conn_dot_off)
        binding.progressCamera.visibility = View.GONE
    }

    private fun toggleScaleMode() {
        useFillScale = !useFillScale
        binding.ivCamera.scaleType = if (useFillScale) {
            ImageView.ScaleType.CENTER_CROP
        } else {
            ImageView.ScaleType.FIT_CENTER
        }
        binding.btnCameraScale.setText(if (useFillScale) R.string.camera_fit else R.string.camera_fill)
        binding.recognitionOverlay.setFillMode(useFillScale)
    }

    private fun triggerFocus() {
        if (focusJob?.isActive == true) return
        focusJob = viewLifecycleOwner.lifecycleScope.launch {
            binding.btnCameraFocus.isEnabled = false
            try {
                val api = RobotManager.apiClient
                if (api == null) {
                    toast("机器人连接未就绪")
                    return@launch
                }
                when (val result = api.focusCamera()) {
                    is ApiResult.Success -> toast(
                        result.data.message.ifBlank { getString(R.string.camera_focus) }
                    )
                    is ApiResult.Error -> toast(result.message)
                }
            } finally {
                if (_binding != null) binding.btnCameraFocus.isEnabled = true
            }
        }
    }

    private fun showModelSettings() {
        val api = RobotManager.apiClient
        if (api == null) {
            toast("机器人连接未就绪")
            return
        }
        CameraModelSettingsDialog.show(
            context = requireContext(),
            api = api,
            scope = lifecycleScope,
            onSaved = {
                stopRecognitionPolling()
                startRecognitionPolling()
            },
        )
    }

    private fun takeSnapshot() {
        if (latestJpeg == null) {
            toast(getString(R.string.camera_no_frame))
            return
        }
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.Q &&
            ContextCompat.checkSelfPermission(
                requireContext(),
                Manifest.permission.WRITE_EXTERNAL_STORAGE,
            ) != PackageManager.PERMISSION_GRANTED
        ) {
            pendingPhotoSave = true
            storagePermissionLauncher.launch(Manifest.permission.WRITE_EXTERNAL_STORAGE)
            return
        }
        saveLatestPhoto()
    }

    private fun saveLatestPhoto() {
        val jpeg = latestJpeg ?: return
        val appContext = requireContext().applicationContext
        val fileName = "camera_${
            SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(Date())
        }.jpg"
        viewLifecycleOwner.lifecycleScope.launch {
            val saved = withContext(Dispatchers.IO) {
                runCatching {
                    if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.Q) {
                        val values = ContentValues().apply {
                            put(MediaStore.Images.Media.DISPLAY_NAME, fileName)
                            put(MediaStore.Images.Media.MIME_TYPE, "image/jpeg")
                            put(
                                MediaStore.Images.Media.RELATIVE_PATH,
                                "${Environment.DIRECTORY_PICTURES}/SubeiGrinder",
                            )
                            put(MediaStore.Images.Media.IS_PENDING, 1)
                        }
                        val resolver = appContext.contentResolver
                        val uri = resolver.insert(
                            MediaStore.Images.Media.EXTERNAL_CONTENT_URI,
                            values,
                        ) ?: throw IllegalStateException("MediaStore insert failed")
                        resolver.openOutputStream(uri)?.use { it.write(jpeg) }
                            ?: throw IllegalStateException("MediaStore output unavailable")
                        values.clear()
                        values.put(MediaStore.Images.Media.IS_PENDING, 0)
                        resolver.update(uri, values, null, null)
                    } else {
                        @Suppress("DEPRECATION")
                        val pictures = Environment.getExternalStoragePublicDirectory(
                            Environment.DIRECTORY_PICTURES
                        )
                        val dir = File(pictures, "SubeiGrinder").apply { mkdirs() }
                        val file = File(dir, fileName)
                        file.outputStream().use { it.write(jpeg) }
                        MediaScannerConnection.scanFile(
                            appContext,
                            arrayOf(file.absolutePath),
                            arrayOf("image/jpeg"),
                            null,
                        )
                    }
                }.isSuccess
            }
            if (_binding == null) return@launch
            binding.tvPhotoHint.setText(
                if (saved) R.string.camera_photo_saved else R.string.camera_photo_failed
            )
            binding.tvPhotoHint.visibility = View.VISIBLE
            toast(getString(
                if (saved) R.string.camera_photo_saved else R.string.camera_photo_failed
            ))
        }
    }

    private fun clearFrame() {
        if (_binding == null) return
        val old = binding.ivCamera.tag as? Bitmap
        binding.ivCamera.setImageDrawable(null)
        binding.ivCamera.tag = null
        latestJpeg = null
        if (old?.isRecycled == false) old.recycle()
        binding.tvCameraError.visibility = View.GONE
        binding.progressCamera.visibility = View.VISIBLE
        binding.tvCameraState.setText(R.string.camera_status_waiting)
        binding.dotCameraStatus.setBackgroundResource(R.drawable.bg_conn_dot_off)
        binding.btnCameraPause.setText(R.string.camera_pause)
        binding.recognitionOverlay.clear()
        binding.tvRecognitionSummary.visibility = View.GONE
        binding.progressModelDownload.visibility = View.GONE
        binding.tvPhotoHint.visibility = View.GONE
    }

    override fun onDestroyView() {
        stopStreaming()
        stopRecognitionPolling()
        clearFrame()
        super.onDestroyView()
        _binding = null
    }

    private companion object {
        const val FRAME_INTERVAL_MS = 83L
        const val MIN_FRAME_GAP_MS = 20L
        const val FAILURE_RETRY_MS = 1_000L
        const val FAILURE_DISPLAY_THRESHOLD = 2
        const val RECOGNITION_POLL_MS = 1_200L
    }
}
