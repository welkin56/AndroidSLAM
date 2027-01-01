package com.example.slamcapture

import android.content.Context
import android.content.Intent
import android.graphics.Bitmap
import android.graphics.BitmapFactory
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import android.text.format.Formatter
import android.util.Log
import android.view.View
import android.widget.Button
import android.widget.ImageView
import android.widget.SeekBar
import android.widget.TextView
import android.widget.Toast
import androidx.appcompat.app.AppCompatActivity
import com.google.android.material.dialog.MaterialAlertDialogBuilder
import org.json.JSONObject
import java.io.File
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import java.util.concurrent.ExecutorService
import java.util.concurrent.Executors

/**
 * 录像查看器：逐帧看相机帧、按原始时间戳 1× 播放、看元数据与内参。
 *
 * 帧列表来自 cam0/data.csv，PNG 在 cam0/data/。解码放在单线程 executor 上，
 * 每次请求带代号（decodeGen），过期结果直接丢弃 —— 拖动/播放跳帧时不会回写旧图。
 * 播放由主线程按挂钟时间选帧：解码跟不上就自然跳帧，保持 1× 速度而不越播越慢。
 */
class RecordingDetailActivity : AppCompatActivity() {

    companion object {
        private const val TAG = "RecordingDetail"

        const val EXTRA_ID = "recording_id"

        /** 播放时选帧的刷新间隔（不控制逐帧节奏，只决定多久重算一次目标帧）。 */
        private const val PLAY_TICK_MS = 33L

        fun intent(ctx: Context, id: String): Intent =
            Intent(ctx, RecordingDetailActivity::class.java).putExtra(EXTRA_ID, id)
    }

    private lateinit var tvTitle: TextView
    private lateinit var tvMeta: TextView
    private lateinit var tvWarn: TextView
    private lateinit var ivFrame: ImageView
    private lateinit var tvFrameEmpty: TextView
    private lateinit var tvFrameInfo: TextView
    private lateinit var sbFrame: SeekBar
    private lateinit var btnPrev: Button
    private lateinit var btnPlay: Button
    private lateinit var btnNext: Button
    private lateinit var btnMeta: Button

    private val mainHandler = Handler(Looper.getMainLooper())
    private var ioExecutor: ExecutorService? = null

    private var info: RecordingStore.RecordingInfo? = null
    private var frames: List<RecordingStore.FrameRef> = emptyList()
    private var metaRaw: String? = null

    private var frameIndex = 0

    /** 最新一次解码请求的代号；worker 结果回来时代号不一致就丢弃。 */
    @Volatile
    private var decodeGen = 0
    private val decodeLock = Any()
    private var decodeWanted: RecordingStore.FrameRef? = null
    private var decodeWantedGen = 0
    private var decodeLoopRunning = false

    private var playing = false
    private var playBaseFrame = 0
    private var playBaseWallMs = 0L

    private val bmpOptions = BitmapFactory.Options().apply {
        inPreferredConfig = Bitmap.Config.RGB_565
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_recording_detail)
        applySystemBarAppearance()

        tvTitle = findViewById(R.id.tvDetailTitle)
        tvMeta = findViewById(R.id.tvDetailMeta)
        tvWarn = findViewById(R.id.tvDetailWarn)
        ivFrame = findViewById(R.id.ivFrame)
        tvFrameEmpty = findViewById(R.id.tvFrameEmpty)
        tvFrameInfo = findViewById(R.id.tvFrameInfo)
        sbFrame = findViewById(R.id.sbFrame)
        btnPrev = findViewById(R.id.btnPrev)
        btnPlay = findViewById(R.id.btnPlay)
        btnNext = findViewById(R.id.btnNext)
        btnMeta = findViewById(R.id.btnMeta)

        btnPrev.setOnClickListener { seekTo(frameIndex - 1, pause = true) }
        btnNext.setOnClickListener { seekTo(frameIndex + 1, pause = true) }
        btnPlay.setOnClickListener {
            if (playing) stopPlayback() else startPlayback()
        }
        btnMeta.setOnClickListener { showMeta() }
        sbFrame.setOnSeekBarChangeListener(object : SeekBar.OnSeekBarChangeListener {
            override fun onProgressChanged(seekBar: SeekBar?, progress: Int, fromUser: Boolean) {
                if (fromUser) seekTo(progress, pause = true)
            }

            override fun onStartTrackingTouch(seekBar: SeekBar?) {}

            override fun onStopTrackingTouch(seekBar: SeekBar?) {}
        })

        renderControls()
        load()
    }

    override fun onStop() {
        super.onStop()
        if (playing) stopPlayback()
    }

    override fun onDestroy() {
        super.onDestroy()
        mainHandler.removeCallbacksAndMessages(null)
        ioExecutor?.shutdownNow()
        ioExecutor = null
    }

    // ---------------- 加载 ----------------

    private fun load() {
        val id = intent.getStringExtra(EXTRA_ID)
        val loaded = id?.let { RecordingStore.infoOf(this, it) }
        if (loaded == null) {
            Toast.makeText(this, "录像不存在", Toast.LENGTH_SHORT).show()
            finish()
            return
        }
        info = loaded
        bindInfo(loaded)

        val exec = Executors.newSingleThreadExecutor()
        ioExecutor = exec
        exec.execute {
            val list = RecordingStore.loadFrames(loaded.dir)
            val meta = try {
                File(loaded.dir, "meta.json").readText()
            } catch (_: Exception) {
                null
            }
            mainHandler.post {
                if (isFinishing || isDestroyed) return@post
                frames = list
                metaRaw = meta
                onLoaded()
            }
        }
    }

    private fun bindInfo(i: RecordingStore.RecordingInfo) {
        tvTitle.text = "录像 ${i.id}"
        val when_ = SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.getDefault()).format(Date(i.createdMs))
        tvMeta.text = buildString {
            append(when_).append(" · ").append(RecordingStore.sourceLabel(i.source))
            if (i.forced) append(" · 强制开始")
            append("\n")
            append("时长 %.1f s · %d 帧 · IMU %d 条 · ".format(Locale.US, i.durationS, i.frames, i.imu))
            append(Formatter.formatShortFileSize(this@RecordingDetailActivity, i.sizeBytes))
        }
        val warns = ArrayList<String>()
        if (i.framesDropped > 0) warns.add("掉帧 ${i.framesDropped}")
        if (i.framesFailed > 0) warns.add("编码失败 ${i.framesFailed}")
        if (i.imuDropped > 0) warns.add("IMU 丢 ${i.imuDropped}")
        if (i.imuGapOver5ms > 0) {
            warns.add("IMU 配对 >5ms ${i.imuGapOver5ms} 次（最大 %.1f ms）".format(Locale.US, i.imuMaxGapMs))
        }
        tvWarn.visibility = if (warns.isEmpty()) View.GONE else View.VISIBLE
        tvWarn.text = warns.joinToString(" · ")
    }

    private fun onLoaded() {
        Log.i(TAG, "打开录像详情 id=${info?.id} 帧数=${frames.size}")
        if (frames.isEmpty()) {
            tvFrameEmpty.text = "这段录像没有相机帧（可能只写了 IMU）"
            tvFrameEmpty.visibility = View.VISIBLE
            tvFrameInfo.text = "0 帧"
            renderControls()
            return
        }
        sbFrame.max = frames.size - 1
        seekTo(0, pause = false)
    }

    // ---------------- 逐帧 / 播放 ----------------

    private fun seekTo(index: Int, pause: Boolean) {
        if (frames.isEmpty()) return
        if (pause) stopPlayback()
        val i = index.coerceIn(0, frames.size - 1)
        frameIndex = i
        sbFrame.progress = i
        updateFrameInfo()
        requestDecode(frames[i])
        renderControls()
    }

    private fun updateFrameInfo() {
        if (frames.isEmpty()) return
        val ref = frames[frameIndex]
        val rel = (ref.tsNs - frames[0].tsNs) / 1e9
        tvFrameInfo.text = "帧 ${frameIndex + 1} / ${frames.size} · +%.3f s · ts %d".format(
            Locale.US, rel, ref.tsNs
        )
    }

    /**
     * 只保留最新一帧的请求：worker 一次解一帧，解完再看有没有更新的请求。
     * 拖动进度条 / 播放跳帧再快也不会在队列里堆过期解码任务。
     */
    private fun requestDecode(ref: RecordingStore.FrameRef) {
        val gen = ++decodeGen
        var start = false
        synchronized(decodeLock) {
            decodeWanted = ref
            decodeWantedGen = gen
            if (!decodeLoopRunning) {
                decodeLoopRunning = true
                start = true
            }
        }
        if (!start) return
        val exec = ioExecutor
        if (exec == null) {
            synchronized(decodeLock) { decodeLoopRunning = false }
            return
        }
        exec.execute(::decodeLoop)
    }

    private fun decodeLoop() {
        while (true) {
            val ref: RecordingStore.FrameRef
            val gen: Int
            synchronized(decodeLock) {
                val r = decodeWanted
                if (r == null) {
                    decodeLoopRunning = false
                    return
                }
                ref = r
                gen = decodeWantedGen
                decodeWanted = null
            }
            val bmp = try {
                BitmapFactory.decodeFile(ref.file.absolutePath, bmpOptions)
            } catch (_: Exception) {
                null
            }
            if (gen != decodeGen) continue   // 已有更新请求，这张不用回传
            mainHandler.post {
                if (gen != decodeGen || isFinishing || isDestroyed) return@post
                ivFrame.setImageBitmap(bmp)
                tvFrameEmpty.visibility = if (bmp == null) View.VISIBLE else View.GONE
                if (bmp == null) tvFrameEmpty.text = "这一帧图片读取失败"
            }
        }
    }

    private fun startPlayback() {
        if (frames.isEmpty() || playing) return
        // 已经停在最后一帧时，从第一帧重新播。
        if (frameIndex >= frames.size - 1) {
            frameIndex = 0
            sbFrame.progress = 0
            updateFrameInfo()
            requestDecode(frames[0])
        }
        playing = true
        playBaseFrame = frameIndex
        playBaseWallMs = SystemClock.uptimeMillis()
        renderControls()
        mainHandler.removeCallbacks(playTick)
        mainHandler.post(playTick)
        Log.i(TAG, "播放录像 ${info?.id}：从帧 $frameIndex 开始")
    }

    private fun stopPlayback() {
        if (!playing) return
        playing = false
        mainHandler.removeCallbacks(playTick)
        renderControls()
    }

    private val playTick = object : Runnable {
        override fun run() {
            if (!playing || frames.isEmpty()) return
            val elapsedNs = (SystemClock.uptimeMillis() - playBaseWallMs) * 1_000_000L
            val targetTs = frames[playBaseFrame].tsNs + elapsedNs
            val lastTs = frames.last().tsNs

            var idx = playBaseFrame
            while (idx + 1 < frames.size && frames[idx + 1].tsNs <= targetTs) idx++
            if (idx != frameIndex) {
                frameIndex = idx
                sbFrame.progress = idx
                updateFrameInfo()
                requestDecode(frames[idx])
                renderControls()
            }
            if (idx >= frames.size - 1 && targetTs >= lastTs) {
                stopPlayback()
                return
            }
            mainHandler.postDelayed(this, PLAY_TICK_MS)
        }
    }

    private fun renderControls() {
        val has = frames.isNotEmpty()
        btnPrev.isEnabled = has && frameIndex > 0
        btnNext.isEnabled = has && frameIndex < frames.size - 1
        btnPlay.isEnabled = has
        btnPlay.text = if (playing) "暂停" else "播放"
        sbFrame.isEnabled = has
    }

    private fun showMeta() {
        val raw = metaRaw
        val text = if (raw == null) {
            "没有 meta.json"
        } else {
            try {
                JSONObject(raw).toString(2)
            } catch (_: Exception) {
                raw
            }
        }
        MaterialAlertDialogBuilder(this)
            .setTitle("元数据")
            .setMessage(text)
            .setPositiveButton("关闭", null)
            .show()
    }
}
