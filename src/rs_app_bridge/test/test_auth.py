import os, tempfile
from rs_app_bridge.auth_store import AuthStore, md5_hex, ROLE_ADMIN

def test_default_admin_and_login():
    st = AuthStore(os.path.join(tempfile.mkdtemp(), 'u.db'))
    row = st.get_by_name('admin')
    assert row['role'] == ROLE_ADMIN
    assert st.check_password(row, 'admin') and st.check_password(row, md5_hex('admin'))
    assert not st.check_password(row, 'x')
    st.update_user(row['id'], password='new')
    assert st.check_password(st.get(row['id']), 'new')
    assert not st.seed_default_admin()
