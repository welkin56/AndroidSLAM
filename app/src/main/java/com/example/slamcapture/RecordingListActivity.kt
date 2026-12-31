package com.example.slamcapture

import android.content.ActivityNotFoundException
import android.content.Context
import android.content.Intent
import android.os.Bundle
import android.text.format.Formatter
import android.util.Log
import android.view.View
import android.view.ViewGroup
import android.widget.BaseAdapter
import android.widget.ListView
import android.widget.TextView
import android.widget.Toast
import androidx.appcompat.app.AppCompatActivity
import androidx.core.content.FileProvider
import com.google.android.material.card.MaterialCardView
import com.google.android.material.color.MaterialColors
import com.google.android.material.dialog.MaterialAlertDialogBuilder
import com.google.android.material.R as MaterialR
import java.io.File
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

/**
 * 录像库列表：看全部原始录像，长按导出（zip 分享）或删除。
 *
 * 录像不属于某张地图，所以入口在首页、和「录制模式 / 标定」并列。
 * 点击一行是查看器接口（阶段 3 再做），当前只提示。
 * 带 extra 进来的 id 会高亮描边 —— 从「保存这一趟？」或录制页跳来时指出关联的录像。
 */
class RecordingListActivity : AppCompatActivity() {

    companion object {
        private const val TAG = "RecordingList"

        const val EXTRA_HIGHLIGHT = "highlight_ids"

        /** 地图目录名：只显示该地图 run json 引用的录像。 */
        const val EXTRA_MAP = "map_dir"

        fun intent(
            ctx: Context,
            highlight: Collection<String> = emptyList(),
            mapDir: String? = null,
        ): Intent =
            Intent(ctx, RecordingListActivity::class.java).apply {
                if (highlight.isNotEmpty()) putStringArrayListExtra(EXTRA_HIGHLIGHT, ArrayList(highlight))
                if (mapDir != null) putExtra(EXTRA_MAP, mapDir)
            }
    }

    private enum class SourceFilter(val label: String, val key: String?) {
        ALL("全部", null),
        CAPTURE("录制页", "capture"),
        SLAM("SLAM 内", "slam"),
    }

    private lateinit var list: ListView
    private lateinit var tvEmpty: TextView
    private lateinit var tvMeta: TextView
    private lateinit var tvHint: TextView
    private lateinit var tvSection: TextView
    private lateinit var chipFilterAll: TextView
    private lateinit var chipFilterCapture: TextView
    private lateinit var chipFilterSlam: TextView
    private lateinit var chipSortTime: TextView

    /** 地图限定范围（null = 全部录像）与其允许的 id 集合。 */
    private var mapDirName: String? = null
    private val mapScopeIds = HashSet<String>()

    private var sourceFilter = SourceFilter.ALL

    /** 时间排序方向：默认最新在前（false = 降序）。 */
    private var asc = false

    /** 地图限定后的全部录像（筛选/排序前）。 */
    private var scoped: List<RecordingStore.RecordingInfo> = emptyList()
    private var items: List<RecordingStore.RecordingInfo> = emptyList()
    private val highlight = HashSet<String>()

    /** 正在打包的录像 id；一次只允许一段，避免大文件并发写。 */
    private var zippingId: String? = null

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_recording_list)
        applySystemBarAppearance()

        list = findViewById(R.id.recList)
        tvEmpty = findViewById(R.id.tvRecEmpty)
        tvMeta = findViewById(R.id.tvRecMeta)
        tvHint = findViewById(R.id.tvRecHint)
        tvSection = findViewById(R.id.tvRecSection)
        chipFilterAll = findViewById(R.id.chipFilterAll)
        chipFilterCapture = findViewById(R.id.chipFilterCapture)
        chipFilterSlam = findViewById(R.id.chipFilterSlam)
        chipSortTime = findViewById(R.id.chipSortTime)

        mapDirName = intent.getStringExtra(EXTRA_MAP)
        intent.getStringArrayListExtra(EXTRA_HIGHLIGHT)?.let { highlight.addAll(it) }

        chipFilterAll.setOnClickListener { pickFilter(SourceFilter.ALL) }
        chipFilterCapture.setOnClickListener { pickFilter(SourceFilter.CAPTURE) }
        chipFilterSlam.setOnClickListener { pickFilter(SourceFilter.SLAM) }
        chipSortTime.setOnClickListener {
            asc = !asc
            Log.i(TAG, "录像排序：${if (asc) "时间升序" else "时间降序"}")
            applyView()
        }
        list.adapter = RecAdapter()
    }

    override fun onStart() {
        super.onStart()
        reload()
    }

    private fun reload() {
        val all = RecordingStore.list(this)
        if (mapDirName != null) {
            val maps = File(getExternalFilesDir(null) ?: filesDir, "maps")
            mapScopeIds.clear()
            mapScopeIds.addAll(RecordingStore.mapRecordingIds(File(maps, mapDirName!!)))
            // 当前这趟还没写 run json 的录像也在里面（从「保存这一趟？」带过来的）。
            mapScopeIds.addAll(highlight)
            scoped = all.filter { it.id in mapScopeIds }
        } else {
            mapScopeIds.clear()
            scoped = all
        }
        if (zippingId != null && scoped.none { it.id == zippingId }) zippingId = null
        applyView()
    }

    private fun pickFilter(f: SourceFilter) {
        if (sourceFilter == f) return
        sourceFilter = f
        Log.i(TAG, "录像筛选：${f.label}")
        applyView()
    }

    /** 对地图限定后的列表做来源筛选 + 时间排序，再刷新界面。 */
    private fun applyView() {
        val key = sourceFilter.key
        val filtered = if (key == null) scoped else scoped.filter { it.source.equals(key, ignoreCase = true) }
        items = filtered.sortedBy { it.createdMs }.let { if (asc) it else it.reversed() }

        val total = items.sumOf { it.sizeBytes }
        tvMeta.text = buildString {
            mapDirName?.let { append(it).append(" · ") }
            if (items.isEmpty()) {
                append("0 段")
            } else {
                append("${items.size} 段")
                if (items.size != scoped.size) append(" / 共 ${scoped.size} 段")
                append(" · 共 ")
                append(Formatter.formatShortFileSize(this@RecordingListActivity, total))
            }
        }
        tvSection.text = if (mapDirName != null) "本图录像" else "全部录像"

        // 排序芯片常亮；筛选芯片选中态填主色。
        chipSortTime.text = "时间${if (asc) " ↑" else " ↓"}"
        applyChip(chipSortTime, true)
        applyChip(chipFilterAll, sourceFilter == SourceFilter.ALL)
        applyChip(chipFilterCapture, sourceFilter == SourceFilter.CAPTURE)
        applyChip(chipFilterSlam, sourceFilter == SourceFilter.SLAM)

        val empty = items.isEmpty()
        list.visibility = if (empty) View.GONE else View.VISIBLE
        tvEmpty.visibility = if (empty) View.VISIBLE else View.GONE
        tvHint.visibility = if (empty) View.GONE else View.VISIBLE
        if (empty) {
            tvEmpty.text = when {
                scoped.isNotEmpty() -> "当前筛选下没有录像\n\n换成「全部」看看其它来源的记录。"
                mapDirName != null -> "这张地图没有关联录像\n\n在 SLAM 里打开「录制落盘」跑一趟并保存后，录像会出现在这里。"
                else -> "还没有录像\n\n在录制模式录制，或在 SLAM 里打开「录制落盘」，录像会出现在这里。"
            }
        }
        (list.adapter as? BaseAdapter)?.notifyDataSetChanged()
    }

    /** 芯片的选中态：填主色 + 文字反白；与标定列表同一套芯片样式。 */
    private fun applyChip(v: TextView, on: Boolean) {
        v.setBackgroundResource(if (on) R.drawable.bg_chip_selected else R.drawable.bg_chip)
        v.setPadding(dp(10), dp(5), dp(10), dp(5))
        v.setTextColor(
            MaterialColors.getColor(
                v,
                if (on) MaterialR.attr.colorOnPrimary else MaterialR.attr.colorOnSurfaceVariant,
            )
        )
    }

    private fun dp(v: Int): Int = (v * resources.displayMetrics.density).toInt()

    private fun sourceLabel(source: String): String = when (source.lowercase(Locale.US)) {
        "slam" -> "SLAM 内"
        "capture" -> "录制页"
        else -> "未知来源"
    }

    private fun timeLabel(ms: Long): String =
        SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.getDefault()).format(Date(ms))

    private inner class RecAdapter : BaseAdapter() {
        override fun getCount() = items.size
        override fun getItem(position: Int) = items[position]
        override fun getItemId(position: Int) = items[position].id.hashCode().toLong()

        override fun getView(position: Int, convertView: View?, parent: ViewGroup): View {
            val v = convertView ?: layoutInflater.inflate(R.layout.item_recording_row, parent, false)
            val info = items[position]
            val card = v.findViewById<MaterialCardView>(R.id.recCard)

            val marked = info.id in highlight
            card.strokeColor = MaterialColors.getColor(
                card,
                if (marked) MaterialR.attr.colorPrimary else MaterialR.attr.colorOutlineVariant,
            )
            card.strokeWidth = ((if (marked) 2f else 1f) * resources.displayMetrics.density).toInt()

            val title = buildString {
                append(timeLabel(info.createdMs))
                append(" · ").append(sourceLabel(info.source))
                if (info.forced) append(" · 强制开始")
            }
            v.findViewById<TextView>(R.id.tvRecTitle).text = title

            v.findViewById<TextView>(R.id.tvRecSub).text = if (zippingId == info.id) {
                "打包中…"
            } else {
                buildString {
                    append("时长 %.1f s".format(Locale.US, info.durationS))
                    append(" · ${info.frames} 帧")
                    append(" · IMU ${info.imu} 条")
                    append(" · ${Formatter.formatShortFileSize(this@RecordingListActivity, info.sizeBytes)}")
                }
            }

            val warnTv = v.findViewById<TextView>(R.id.tvRecWarn)
            val warns = ArrayList<String>()
            if (info.framesDropped > 0) warns.add("掉帧 ${info.framesDropped}")
            if (info.imuDropped > 0) warns.add("IMU 丢 ${info.imuDropped}")
            if (info.imuGapOver5ms > 0) {
                warns.add(
                    "IMU 配对 >5ms ${info.imuGapOver5ms} 次（最大 %.1f ms）"
                        .format(Locale.US, info.imuMaxGapMs)
                )
            }
            warnTv.visibility = if (warns.isEmpty()) View.GONE else View.VISIBLE
            warnTv.text = warns.joinToString(" · ")

            card.setOnClickListener { openDetail(info) }
            card.setOnLongClickListener {
                if (zippingId != null) {
                    Toast.makeText(this@RecordingListActivity, "正在打包，请稍候", Toast.LENGTH_SHORT).show()
                } else {
                    showActions(info)
                }
                true
            }
            return v
        }
    }

    /** 查看器接口：阶段 3 在这里打开逐帧 / 播放页，现在只提示。 */
    private fun openDetail(info: RecordingStore.RecordingInfo) {
        Log.i(TAG, "查看录像 ${info.id}（查看器未实现）")
        Toast.makeText(this, "查看功能暂未开放，当前长按可导出或删除", Toast.LENGTH_SHORT).show()
    }

    private fun showActions(info: RecordingStore.RecordingInfo) {
        MaterialAlertDialogBuilder(this)
            .setTitle("${timeLabel(info.createdMs)} · ${sourceLabel(info.source)}")
            .setItems(arrayOf("导出（压缩为 zip 并分享）", "删除")) { _, which ->
                if (which == 0) startExport(info) else askDelete(info)
            }
            .setNegativeButton("取消", null)
            .show()
    }

    /**
     * 后台打包到 files/share/recording-<id>.zip（FileProvider 已暴露 share/），
     * 完成后用系统分享发出。目录太大不能直接分享，必须先压成单个文件。
     */
    private fun startExport(info: RecordingStore.RecordingInfo) {
        if (zippingId != null) {
            Toast.makeText(this, "正在打包上一段，请稍候", Toast.LENGTH_SHORT).show()
            return
        }
        zippingId = info.id
        (list.adapter as? BaseAdapter)?.notifyDataSetChanged()
        Log.i(TAG, "开始导出录像：${info.id}")

        Thread({
            val shareDir = File(getExternalFilesDir(null) ?: filesDir, "share")
            // 只留最近一次导出的压缩包，避免 share/ 里堆满旧 zip。
            shareDir.listFiles { f -> f.isFile && f.name.startsWith("recording-") && f.name.endsWith(".zip") }
                ?.forEach { it.delete() }
            val out = File(shareDir, "recording-${info.id}.zip")
            val ok = RecordingStore.zipDir(info.dir, out)
            runOnUiThread {
                zippingId = null
                if (isFinishing || isDestroyed) {
                    if (ok) out.delete()
                    return@runOnUiThread
                }
                (list.adapter as? BaseAdapter)?.notifyDataSetChanged()
                if (!ok) {
                    Toast.makeText(this, "导出失败，详情见日志", Toast.LENGTH_LONG).show()
                    return@runOnUiThread
                }
                Log.i(TAG, "导出完成：${out.absolutePath}（${out.length()} B）")
                shareZip(out)
            }
        }, "rec-export-${info.id}").start()
    }

    private fun shareZip(zip: File) {
        try {
            val uri = FileProvider.getUriForFile(this, "$packageName.share", zip)
            val send = Intent(Intent.ACTION_SEND).apply {
                type = "application/zip"
                putExtra(Intent.EXTRA_STREAM, uri)
                addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION)
            }
            startActivity(Intent.createChooser(send, "分享录像压缩包"))
        } catch (e: ActivityNotFoundException) {
            Log.e(TAG, "没有可接收文件的应用", e)
            Toast.makeText(this, "没有可用于分享的应用；文件在 ${zip.absolutePath}", Toast.LENGTH_LONG).show()
        } catch (e: Exception) {
            Log.e(TAG, "分享失败", e)
            Toast.makeText(this, "分享失败：${e.message}", Toast.LENGTH_LONG).show()
        }
    }

    private fun askDelete(info: RecordingStore.RecordingInfo) {
        val refs = RecordingStore.referencingMaps(this, info.id)
        val msg = buildString {
            append(timeLabel(info.createdMs)).append(" · ").append(sourceLabel(info.source)).append("\n\n")
            append(Formatter.formatShortFileSize(this@RecordingListActivity, info.sizeBytes))
            append(" · ${info.frames} 帧 · IMU ${info.imu} 条\n\n")
            append(info.dir.absolutePath).append("\n\n")
            if (refs.isNotEmpty()) {
                append("注意：仍被 ${refs.size} 张地图引用（${refs.joinToString("、")}），")
                append("删除后这些地图关联的录像会找不到。\n\n")
            }
            append("删除后不可恢复。")
        }
        MaterialAlertDialogBuilder(this)
            .setTitle("删除录像？")
            .setMessage(msg)
            .setPositiveButton("删除") { _, _ ->
                val ok = RecordingStore.delete(this, info.id)
                Log.i(TAG, "删除录像 ${info.id}：${if (ok) "成功" else "失败"}（引用地图 ${refs.size} 张）")
                if (!ok) Toast.makeText(this, "删除失败，详情见日志", Toast.LENGTH_LONG).show()
                reload()
            }
            .setNegativeButton("取消", null)
            .show()
    }
}
