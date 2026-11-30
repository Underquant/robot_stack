package com.subei.ros2grindmaster.ui.activity

import android.app.AlertDialog
import android.content.Intent
import android.os.Bundle
import android.text.InputType
import android.view.LayoutInflater
import android.view.View
import android.view.ViewGroup
import android.widget.EditText
import android.widget.TextView
import androidx.activity.result.ActivityResultLauncher
import androidx.activity.result.contract.ActivityResultContracts
import com.subei.ros2grindmaster.widget.dialog.common.CommonToast
import com.subei.ros2grindmaster.widget.dialog.common.resolveThemeColor
import com.subei.ros2grindmaster.widget.dialog.guardedOperation
import com.subei.ros2grindmaster.widget.dialog.orThrow
import androidx.lifecycle.lifecycleScope
import androidx.recyclerview.widget.LinearLayoutManager
import androidx.recyclerview.widget.RecyclerView
import androidx.swiperefreshlayout.widget.SwipeRefreshLayout
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.data.model.UserInfo
import com.subei.ros2grindmaster.network.api.ApiResult
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.manager.TokenManager
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.util.confirmDelete
import com.subei.ros2grindmaster.widget.util.applyListEntrance
import com.subei.ros2grindmaster.widget.util.playEntryAnimation

import kotlinx.coroutines.launch

class MyUserListActivity : BaseActivity() {

    private lateinit var recyclerView: RecyclerView
    private lateinit var swipeRefresh: SwipeRefreshLayout
    private lateinit var emptyState: View
    private lateinit var btnAdd: TextView
    private val userList = mutableListOf<UserInfo>()
    private lateinit var adapter: UserAdapter2

    private val editUserLauncher: ActivityResultLauncher<Intent> =
        registerForActivityResult(ActivityResultContracts.StartActivityForResult()) { result ->
            if (result.resultCode == RESULT_OK) loadUsers()
        }

    private val addUserLauncher: ActivityResultLauncher<Intent> =
        registerForActivityResult(ActivityResultContracts.StartActivityForResult()) { result ->
            if (result.resultCode == RESULT_OK) loadUsers()
        }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_my_user_list)

        setupTopBar("人员管理") // UI 显示用硬编码中文字符串

        recyclerView = findViewById(R.id.userRecyclerView)
        emptyState = findViewById(R.id.emptyState)
        swipeRefresh = findViewById(R.id.swipeRefresh)
        // 下拉刷新：进度圈取主题强调色（与 fragment_device 保持一致）
        swipeRefresh.setColorSchemeColors(resolveThemeColor(this, R.attr.sb_accent_cyan))
        btnAdd = findViewById(R.id.btnAddUser)

        recyclerView.layoutManager = LinearLayoutManager(this)
        adapter = UserAdapter2(userList) { user ->
            // 长按弹出操作菜单（禁用/重置密码/删除）
            if (user.username == "admin") {
                CommonToast.show(this, "不能编辑 admin 用户") // UI 显示用硬编码中文字符串
                return@UserAdapter2
            }
            val options = arrayOfNulls<String>(if (user.id == TokenManager.getUserId()) 1 else 4).apply {
                this[0] = "编辑用户" // UI 显示用硬编码中文字符串
                if (user.id != TokenManager.getUserId()) {
                    this[1] = if (user.status == 1) "禁用账号" else "启用账号" // UI 显示用硬编码中文字符串
                    this[2] = "重置密码" // UI 显示用硬编码中文字符串
                    this[3] = "删除用户" // UI 显示用硬编码中文字符串
                }
            }
            AlertDialog.Builder(this)
                .setTitle(user.username)
                .setItems(options) { _, which ->
                    when (which) {
                        0 -> editUserLauncher.launch(Intent(this, MyUserEditActivity::class.java).apply {
                            putExtra(MyUserEditActivity.EXTRA_USER, user)
                        })
                        1 -> toggleUserStatus(user)
                        2 -> {
                            resetPassword(user)
                        }
                        3 -> deleteUser(user)
                    }
                }
                .show()
        }.also { adapter ->
            // 短按直接进入编辑页面
            adapter.setOnItemClickListener { user ->
                if (user.username == "admin") {
                    CommonToast.show(this, "不能编辑 admin 用户")
                    return@setOnItemClickListener
                }
                editUserLauncher.launch(Intent(this, MyUserEditActivity::class.java).apply {
                    putExtra(MyUserEditActivity.EXTRA_USER, user)
                })
            }
        }
        recyclerView.adapter = adapter
        recyclerView.applyListEntrance()

        swipeRefresh.setOnRefreshListener { loadUsers() }
        btnAdd.setOnClickListener {
            addUserLauncher.launch(Intent(this, MyUserAddActivity::class.java))
        }

        loadUsers()

        // 设置主题色
        val colors = ThemeManager.currentColors
        btnAdd.background.setTint(colors.accentCyan)
        playEntryAnimation()
    }

    private fun loadUsers() {
        lifecycleScope.launch {
            swipeRefresh.isRefreshing = true
            when (val result = RobotManager.apiClient?.fetchUsers()) {
                is ApiResult.Success -> {
                    val users = result.data.data?.users
                    if (users != null) {
                        userList.clear()
                        userList.addAll(users)
                        adapter.notifyDataSetChanged()
                    }
                    if (userList.isEmpty()) {
                        emptyState.visibility = View.VISIBLE
                        recyclerView.visibility = View.GONE
                    } else {
                        emptyState.visibility = View.GONE
                        recyclerView.visibility = View.VISIBLE
                    }
                }
                is ApiResult.Error -> {
                    emptyState.visibility = View.VISIBLE
                    recyclerView.visibility = View.GONE
                    CommonToast.show(this@MyUserListActivity, result.message)
                }
                null -> {
                    emptyState.visibility = View.VISIBLE
                    recyclerView.visibility = View.GONE
                    CommonToast.show(this@MyUserListActivity, "客户端未初始化")
                }
            }
            swipeRefresh.isRefreshing = false
        }
    }

    private fun toggleUserStatus(user: UserInfo) {
        val newStatus = if (user.status == 1) 0 else 1
        lifecycleScope.launch {
            val ok = this@MyUserListActivity.guardedOperation(
                loadingMsg = if (newStatus == 1) "启用中..." else "禁用中...",
                okText = if (newStatus == 1) "用户已启用" else "用户已禁用",
                actionName = if (newStatus == 1) "启用用户" else "禁用用户",
            ) {
                // orThrow: 原先这里把 updateUser 的返回值当最后一条表达式丢掉，
                // 后端回 Error 或未连接时也会弹「✅ 用户已启用/已禁用」
                RobotManager.apiClient?.updateUser(user.id, mapOf("status" to (newStatus == 1))).orThrow()
            }
            if (ok) loadUsers()
        }
    }

    private fun resetPassword(user: UserInfo) {
        val et = EditText(this).apply {
            hint = "新密码（至少6位）"
            inputType = InputType.TYPE_CLASS_TEXT or InputType.TYPE_TEXT_VARIATION_PASSWORD
        }
        AlertDialog.Builder(this)
            .setTitle("重置 ${user.username} 的密码")
            .setView(et)
            .setPositiveButton("确定") { _, _ ->
                val pass = et.text.toString().trim()
                if (pass.length < 6) return@setPositiveButton
                lifecycleScope.launch {
                    val ok = this@MyUserListActivity.guardedOperation(
                        loadingMsg = "重置密码中...",
                        okText = "密码已重置",
                        actionName = "重置密码",
                    ) {
                        // 同 toggleUserStatus：不判返回值会把"密码没改成"报成「✅ 密码已重置」，
                        // 管理员据此把旧密码作废，用户登不上也拿不到新密码
                        RobotManager.apiClient?.updateUser(user.id, mapOf("password" to pass)).orThrow()
                    }
                    if (ok) loadUsers()
                }
            }
            .setNegativeButton("取消", null)
            .show()
    }

    private fun deleteUser(user: UserInfo) {
        confirmDelete(
            "确定要删除用户「${user.username}」吗？此操作不可撤销。",
            title = "删除用户",
        ) {
            lifecycleScope.launch {
                val ok = this@MyUserListActivity.guardedOperation(
                    loadingMsg = "删除中...",
                    okText = "用户已删除",
                    actionName = "删除用户",
                ) {
                    RobotManager.apiClient?.deleteUser(user.id).orThrow()
                }
                if (ok) loadUsers()
            }
        }
    }
}

class UserAdapter2(
    private val users: List<UserInfo>,
    private val onLongClick: (UserInfo) -> Unit
) : RecyclerView.Adapter<UserAdapter2.ViewHolder>() {

    private var onItemClick: ((UserInfo) -> Unit)? = null

    fun setOnItemClickListener(listener: (UserInfo) -> Unit) {
        onItemClick = listener
    }

    class ViewHolder(itemView: View) : RecyclerView.ViewHolder(itemView) {
        val tvUsername: TextView = itemView.findViewById(R.id.tvUsername)
        val tvNickname: TextView = itemView.findViewById(R.id.tvNickname)
        val tvRole: TextView = itemView.findViewById(R.id.tvRole)
        val tvStatus: TextView = itemView.findViewById(R.id.tvStatus)
    }

    override fun onCreateViewHolder(parent: ViewGroup, viewType: Int): ViewHolder {
        val v = LayoutInflater.from(parent.context).inflate(R.layout.item_sys_user, parent, false)
        return ViewHolder(v)
    }

    override fun onBindViewHolder(holder: ViewHolder, position: Int) {
        val user = users[position]
        holder.tvUsername.text = user.username
        holder.tvNickname.text = user.nickname.ifEmpty { "-" }
        holder.tvRole.text = when (user.role) { 1 -> "管理员"; 2 -> "操作员"; else -> "只读" } // UI 显示用硬编码中文字符串
        holder.tvStatus.text = if (user.status == 1) "正常" else "已禁用" // UI 显示用硬编码中文字符串
        holder.tvStatus.setTextColor(
            if (user.status == 1) ThemeManager.currentColors.accentGreen else ThemeManager.currentColors.accentRed
        )
        holder.itemView.setOnClickListener { v ->
            onItemClick?.invoke(user) ?: onLongClick(user)
        }
        holder.itemView.setOnLongClickListener {
            onLongClick(user)
            true
        }
    }

    override fun getItemCount() = users.size
}
