package com.example.slamcapture

import android.content.Context
import android.util.Log
import org.json.JSONObject
import java.io.File
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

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

    /** 删除一段录像。 */
    fun delete(ctx: Context, id: String): Boolean {
        val dir = find(ctx, id) ?: return false
        return dir.deleteRecursively()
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

        // ① 录制页的旧录像。
        val sessions = File(ext, LEGACY_SESSIONS).listFiles { f ->
            f.isDirectory && f.name.startsWith("session_") && !f.name.endsWith(".deleting")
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
