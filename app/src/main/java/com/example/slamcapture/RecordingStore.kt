package com.example.slamcapture

import android.content.Context
import android.util.Log
import org.json.JSONObject
import java.io.BufferedOutputStream
import java.io.File
import java.io.FileOutputStream
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import java.util.zip.ZipEntry
import java.util.zip.ZipOutputStream

/**
 * 录像库：所有原始录像（相机帧 + IMU）的统一存放处。
 *
 * 目录布局：<外部 files>/recordings/<id>/，内部沿用 SessionWriter 的 EuRoC 格式。
 * 录像写完即不可变；地图/趟只通过 id 软引用，不复制，也不随地图删除。
 */
object RecordingStore {

    private const val TAG = "RecordingStore"

    /** 录像库目录名，与 maps/ 同级。 */
    const val DIR = "recordings"

    private const val LEGACY_SESSIONS = "sessions"

    /** 录像库根目录。 */
    fun root(ctx: Context): File =
        File(ctx.getExternalFilesDir(null) ?: ctx.filesDir, DIR)

    /** 新建一段录像的目录：recordings/<yyyyMMdd-HHmmss>[-n]，mkdirs 成功即占位。 */
    @Synchronized
    fun newRecordingDir(ctx: Context): File {
        val root = root(ctx)
        root.mkdirs()
        val stamp = SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(Date())
        var d = File(root, stamp)
        var n = 2
        while (d.exists()) {
            d = File(root, "$stamp-$n")
            n++
        }
        d.mkdirs()
        return d
    }

    /** 按 id 找录像目录；id 只允许目录名。 */
    fun find(ctx: Context, id: String): File? {
        if (id.isEmpty() || id.contains('/') || id.contains('\\') || id == "." || id == "..") {
            return null
        }
        return File(root(ctx), id).takeIf { it.isDirectory }
    }

    /** 删除一段录像：先改名把目录移出列表，再在后台删除，不阻塞调用方。 */
    fun delete(ctx: Context, id: String): Boolean {
        val dir = find(ctx, id) ?: return false
        val parent = dir.parentFile ?: return false
        var doomed = File(parent, dir.name + ".deleting")
        if (doomed.exists()) doomed = File(parent, "${dir.name}.deleting.${System.currentTimeMillis()}")
        if (!dir.renameTo(doomed)) {
            // 同目录 rename 极少失败；退化为后台直接删原目录（列表下次刷新才消失）。
            Log.w(TAG, "改名 .deleting 失败，改为后台直接删除：${dir.absolutePath}")
            doomed = dir
        }
        Thread({
            if (!doomed.deleteRecursively()) Log.w(TAG, "删除未完全成功：${doomed.absolutePath}")
        }, "rec-delete").start()
        return true
    }

    /** 是否还有地图目录里的 run json 引用这个 id（用于判断删除录像时会不会变成野引用）。 */
    fun referencedBy(ctx: Context, id: String): Boolean {
        val ext = ctx.getExternalFilesDir(null) ?: ctx.filesDir
        val maps = File(ext, "maps")
        val mapsDirs = maps.listFiles { f -> f.isDirectory } ?: return false
        val needle = "\"$id\""

        for (m in mapsDirs) {
            val files = ArrayList<File>()
            m.listFiles { f -> f.isDirectory && f.name.startsWith("map-") }?.forEach { d ->
                d.listFiles { f -> f.isFile && f.name.endsWith(".json") }?.let { files.addAll(it) }
            }
            File(m, "traj").listFiles { f -> f.isFile && f.name.endsWith(".json") }
                ?.let { files.addAll(it) }
            for (f in files) {
                val text = try {
                    f.readText()
                } catch (_: Exception) {
                    continue
                }
                if (text.contains(needle)) return true
            }
        }
        return false
    }

    /** 录像列表里一行所需的全部信息；字段缺失（老录像、坏 meta）时取 0/空。 */
    data class RecordingInfo(
        val id: String,
        val dir: File,
        val createdMs: Long,
        val source: String,
        val durationS: Double,
        val frames: Long,
        val framesDropped: Long,
        val framesFailed: Long,
        val imu: Long,
        val imuDropped: Long,
        val imuGapOver5ms: Long,
        val imuMaxGapMs: Double,
        val forced: Boolean,
        val sizeBytes: Long,
    )

    /** 列出录像库里的全部录像，按时间倒序。 */
    fun list(ctx: Context): List<RecordingInfo> {
        val root = root(ctx)
        val dirs = root.listFiles { f ->
            f.isDirectory && !f.name.contains(".deleting") && !f.name.startsWith(".")
        } ?: return emptyList()
        return dirs.map { info(it) }.sortedByDescending { it.createdMs }
    }

    private fun info(dir: File): RecordingInfo {
        val meta = try {
            val f = File(dir, "meta.json")
            if (f.isFile) JSONObject(f.readText()) else null
        } catch (_: Exception) {
            null
        }
        return RecordingInfo(
            id = dir.name,
            dir = dir,
            createdMs = createdMs(meta, dir),
            source = meta?.optString("source").orEmpty(),
            durationS = meta?.optDouble("duration_s", 0.0) ?: 0.0,
            frames = meta?.optLong("frames_written", 0L) ?: 0L,
            framesDropped = meta?.optLong("frames_dropped", 0L) ?: 0L,
            framesFailed = meta?.optLong("frames_failed", 0L) ?: 0L,
            imu = meta?.optLong("imu_written", 0L) ?: 0L,
            imuDropped = meta?.optLong("imu_dropped", 0L) ?: 0L,
            imuGapOver5ms = meta?.optLong("imu_gap_over_5ms", 0L) ?: 0L,
            imuMaxGapMs = (meta?.optLong("imu_max_pair_gap_ns", 0L) ?: 0L) / 1e6,
            forced = meta?.optBoolean("forced", false) ?: false,
            sizeBytes = meta?.optLong("size_bytes", 0L)?.takeIf { it > 0L } ?: dirSizeCached(dir),
        )
    }

    /** 优先 meta.created，其次目录名里的时间戳，最后退回 mtime。 */
    private fun createdMs(meta: JSONObject?, dir: File): Long {
        val s = meta?.optString("created").orEmpty()
        if (s.isNotEmpty()) {
            try {
                SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ss", Locale.US).parse(s)?.let { return it.time }
            } catch (_: Exception) {
            }
        }
        if (dir.name.length >= 15) {
            try {
                SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US)
                    .parse(dir.name.substring(0, 15))?.let { return it.time }
            } catch (_: Exception) {
            }
        }
        return dir.lastModified()
    }

    private fun dirSize(dir: File): Long = dir.walkTopDown().filter { it.isFile }.sumOf { it.length() }

    /** 老录像的 meta 没有 size_bytes，退回遍历目录；结果缓存，避免每次刷新都重扫。 */
    private val sizeCache = HashMap<String, Long>()
    private fun dirSizeCached(dir: File): Long = synchronized(sizeCache) {
        sizeCache.getOrPut(dir.absolutePath) { dirSize(dir) }
    }

    /** 引用这个录像的地图目录名（用于删除前提示）。 */
    fun referencingMaps(ctx: Context, id: String): List<String> {
        val ext = ctx.getExternalFilesDir(null) ?: ctx.filesDir
        val maps = File(ext, "maps")
        val mapsDirs = maps.listFiles { f -> f.isDirectory } ?: return emptyList()
        val needle = "\"$id\""
        val out = ArrayList<String>()
        for (m in mapsDirs) {
            val files = ArrayList<File>()
            m.listFiles { f -> f.isDirectory && f.name.startsWith("map-") }?.forEach { d ->
                d.listFiles { f -> f.isFile && f.name.endsWith(".json") }?.let { files.addAll(it) }
            }
            File(m, "traj").listFiles { f -> f.isFile && f.name.endsWith(".json") }
                ?.let { files.addAll(it) }
            val hit = files.any { f ->
                try {
                    f.readText().contains(needle)
                } catch (_: Exception) {
                    false
                }
            }
            if (hit) out.add(m.name)
        }
        return out
    }

    /** 列表 / 详情页展示用的来源标签。 */
    fun sourceLabel(source: String): String = when (source.lowercase(Locale.US)) {
        "slam" -> "SLAM 内"
        "capture" -> "录制页"
        else -> "未知来源"
    }

    /** 按 id 取一条录像的元信息；目录不存在返回 null。 */
    fun infoOf(ctx: Context, id: String): RecordingInfo? =
        find(ctx, id)?.let { info(it) }

    /** 一帧相机图像的时间戳与 PNG 文件。 */
    class FrameRef(val tsNs: Long, val file: File)

    /** 解析 cam0/data.csv，返回按时间戳升序、且图片文件实际存在的帧。 */
    fun loadFrames(dir: File): List<FrameRef> {
        val csv = File(dir, "cam0/data.csv")
        val dataDir = File(dir, "cam0/data")
        val out = ArrayList<FrameRef>()
        try {
            csv.bufferedReader().useLines { lines ->
                for (line in lines) {
                    if (line.isEmpty() || line.startsWith("#")) continue
                    val comma = line.indexOf(',')
                    if (comma <= 0) continue
                    val ts = line.substring(0, comma).toLongOrNull() ?: continue
                    val f = File(dataDir, line.substring(comma + 1).trim())
                    if (f.isFile) out.add(FrameRef(ts, f))
                }
            }
        } catch (e: Exception) {
            Log.w(TAG, "读取相机帧列表失败：${csv.absolutePath}", e)
        }
        out.sortBy { it.tsNs }
        return out
    }

    /** 一张地图目录里所有 run json 引用的录像 id（去重、保持出现顺序）。 */
    fun mapRecordingIds(mapDir: File): List<String> {
        if (!mapDir.isDirectory) return emptyList()
        val files = ArrayList<File>()
        File(mapDir, "traj").listFiles { f -> f.isFile && f.name.endsWith(".json") }
            ?.let { files.addAll(it) }
        mapDir.listFiles { f -> f.isDirectory && f.name.startsWith("map-") }?.forEach { d ->
            d.listFiles { f -> f.isFile && f.name.endsWith(".json") }?.let { files.addAll(it) }
        }
        val out = LinkedHashSet<String>()
        for (f in files) {
            try {
                val arr = JSONObject(f.readText()).optJSONArray("recordings") ?: continue
                for (i in 0 until arr.length()) {
                    val id = arr.optString(i)
                    if (id.isNotEmpty()) out.add(id)
                }
            } catch (_: Exception) {
            }
        }
        return out.toList()
    }

    /** 目录打包为 zip（相对路径 + 顶层目录名）；失败时删除半截文件。 */
    fun zipDir(src: File, dst: File): Boolean {
        val parent = dst.parentFile
        if (parent != null && !parent.exists() && !parent.mkdirs()) return false
        var ok = false
        try {
            ZipOutputStream(BufferedOutputStream(FileOutputStream(dst))).use { zos ->
                val base = src.parentFile?.absolutePath?.length ?: 0
                src.walkTopDown().forEach { f ->
                    val name = f.absolutePath.substring(base + 1).replace(File.separatorChar, '/')
                    if (f.isDirectory) {
                        zos.putNextEntry(ZipEntry("$name/"))
                        zos.closeEntry()
                    } else {
                        zos.putNextEntry(ZipEntry(name))
                        f.inputStream().use { it.copyTo(zos) }
                        zos.closeEntry()
                    }
                }
            }
            ok = true
        } catch (e: Exception) {
            Log.e(TAG, "打包失败：${src.absolutePath} → ${dst.absolutePath}", e)
        }
        if (!ok) dst.delete()
        return ok
    }

    /**
     * 把旧位置里的录像搬进录像库：
     *   sessions/session_<ms>/                 ← 录制页
     *   maps/<图>/rec/<runStamp>/session-M/    ← SLAM 内录制
     *
     * 同一挂载点内只 rename，不复制数据；失败保留原处下次再试。可重复调用。
     * 返回本次搬走的段数。
     */
    @Synchronized
    fun migrateLegacy(ctx: Context): Int {
        val ext = ctx.getExternalFilesDir(null) ?: ctx.filesDir
        val root = root(ctx)
        root.mkdirs()
        var moved = 0

        // 启动时清掉上次没删完的 .deleting 残留（本函数在后台线程运行）。
        root.listFiles { f -> f.isDirectory && f.name.contains(".deleting") }?.forEach { d ->
            if (!d.deleteRecursively()) Log.w(TAG, "清理残留删除目录失败：${d.absolutePath}")
        }
        File(ext, LEGACY_SESSIONS).listFiles { f -> f.isDirectory && f.name.contains(".deleting") }
            ?.forEach { d ->
                if (!d.deleteRecursively()) Log.w(TAG, "清理残留删除目录失败：${d.absolutePath}")
            }

        // ① 录制页的旧录像。
        val sessions = File(ext, LEGACY_SESSIONS).listFiles { f ->
            f.isDirectory && f.name.startsWith("session_") && !f.name.contains(".deleting")
        }.orEmpty()
        for (src in sessions) {
            if (src.listFiles().isNullOrEmpty()) {
                src.delete()
                continue
            }
            val ts = src.name.removePrefix("session_").toLongOrNull()
            val base = if (ts != null) {
                SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(Date(ts))
            } else {
                src.name.removePrefix("session_")
            }
            val created = ts ?: src.lastModified()
            val dst = uniqueDir(root, base)
            if (src.renameTo(dst)) {
                patchMeta(dst, "capture", created, "sessions/${src.name}")
                moved++
            } else {
                Log.e(TAG, "迁移失败，保留原处：${src.absolutePath}")
            }
        }

        // ② SLAM 内录制的旧录像。
        val mapsDirs = File(ext, "maps").listFiles { f -> f.isDirectory }.orEmpty()
        for (m in mapsDirs) {
            val rec = File(m, "rec")
            if (!rec.isDirectory) continue
            val runs = rec.listFiles { f -> f.isDirectory } ?: continue
            for (run in runs) {
                val segs = run.listFiles { f -> f.isDirectory && f.name.startsWith("session-") }.orEmpty()
                for (seg in segs) {
                    if (seg.listFiles().isNullOrEmpty()) {
                        seg.delete()
                        continue
                    }
                    val segNo = seg.name.removePrefix("session-").toIntOrNull()
                    val base = if (segNo != null) "${run.name}-$segNo" else "${run.name}-${seg.name}"
                    val mtime = seg.lastModified()
                    val dst = uniqueDir(root, base)
                    if (seg.renameTo(dst)) {
                        patchMeta(dst, "slam", mtime, "maps/${m.name}/rec/${run.name}/${seg.name}")
                        moved++
                    } else {
                        Log.e(TAG, "迁移失败，保留原处：${seg.absolutePath}")
                    }
                }
                if (run.listFiles().isNullOrEmpty()) run.delete()
            }
            if (rec.listFiles().isNullOrEmpty()) rec.delete()
        }

        if (moved > 0) Log.i(TAG, "旧录像已迁入录像库 $moved 段：${root.absolutePath}")
        return moved
    }

    /** 不创建目录，只挑一个没被占用的名字。 */
    private fun uniqueDir(root: File, base: String): File {
        var d = File(root, base)
        var n = 2
        while (d.exists()) {
            d = File(root, "$base-$n")
            n++
        }
        return d
    }

    /** 给迁入的录像补上 source/created/migrated_from；原有字段保留。 */
    private fun patchMeta(dir: File, source: String, createdMs: Long, from: String) {
        val f = File(dir, "meta.json")
        try {
            val o = if (f.isFile) JSONObject(f.readText()) else JSONObject()
            if (!o.has("source")) o.put("source", source)
            if (!o.has("created")) {
                o.put("created", SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ss", Locale.US).format(Date(createdMs)))
            }
            if (!o.has("migrated_from")) o.put("migrated_from", from)
            val tmp = File(dir, "meta.json.tmp")
            tmp.writeText(o.toString())
            if (!tmp.renameTo(f)) tmp.delete()
        } catch (e: Exception) {
            Log.w(TAG, "补写 meta.json 失败：${f.absolutePath}", e)
        }
    }
}
