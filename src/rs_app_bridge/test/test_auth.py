import os, tempfile
from rs_app_bridge.auth_store import AuthStore, md5_hex, ROLE_ADMIN

def test_default_admin_and_login():
    st = AuthStore(os.path.join(tempfile.mkdtemp(), 'u.db'))
    row = st.get_by_name('admin')
    assert row['role'] == ROLE_ADMIN
    assert st.check_password(row, 'admin123') and st.check_password(row, md5_hex('admin123'))
    assert not st.check_password(row, 'admin')
    assert not st.check_password(row, 'x')
    st.update_user(row['id'], password='new')
    assert st.check_password(st.get(row['id']), 'new')
    assert not st.seed_default_admin()
    assert st.check_password(st.get(row['id']), 'new')  # 自定义密码不被覆盖


def test_seed_upgrades_legacy_default_password():
    """旧库里仍是 admin/admin 的默认账户，启动时自动升级到 admin123。"""
    st = AuthStore(os.path.join(tempfile.mkdtemp(), 'u.db'))
    row = st.get_by_name('admin')
    st.update_user(row['id'], password='admin')  # 模拟旧版本默认密码
    assert not st.seed_default_admin()
    assert st.check_password(st.get(row['id']), 'admin123')
    assert not st.check_password(st.get(row['id']), 'admin')
