"""账号管理命令行（在机器人上执行）。

  ros2 run rs_app_bridge user_admin list
  ros2 run rs_app_bridge user_admin add <用户名> <密码> [--role 1|2|3] [--nickname 昵称]
  ros2 run rs_app_bridge user_admin passwd <用户名> <新密码>
  ros2 run rs_app_bridge user_admin role <用户名> <1|2|3>
  ros2 run rs_app_bridge user_admin del <用户名>
"""
import argparse
import sys

from .auth_store import ROLE_ADMIN, VALID_ROLES, store


def main(argv=None):
    p = argparse.ArgumentParser(prog='user_admin')
    sp = p.add_subparsers(dest='cmd', required=True)
    sp.add_parser('list')
    a = sp.add_parser('add'); a.add_argument('username'); a.add_argument('password')
    a.add_argument('--role', type=int, default=2, choices=VALID_ROLES); a.add_argument('--nickname')
    c = sp.add_parser('passwd'); c.add_argument('username'); c.add_argument('password')
    r = sp.add_parser('role'); r.add_argument('username'); r.add_argument('role', type=int, choices=VALID_ROLES)
    d = sp.add_parser('del'); d.add_argument('username')
    args = p.parse_args(argv)
    st = store()

    if args.cmd == 'list':
        for u in st.list():
            print(f"{u['id']:>3}  {u['username']:<16} role={u['role']}  status={u['status']}  {u['nickname']}")
        return 0
    if args.cmd == 'add':
        if st.get_by_name(args.username):
            print('用户名已存在'); return 1
        st.create_user(args.username, args.password, args.nickname, args.role)
        print('已创建'); return 0
    row = st.get_by_name(args.username)
    if row is None:
        print('用户不存在'); return 1
    admins = sum(1 for u in st.list() if u['role'] == ROLE_ADMIN)
    if args.cmd == 'passwd':
        st.update_user(row['id'], password=args.password)
    elif args.cmd == 'role':
        if row['role'] == ROLE_ADMIN and args.role != ROLE_ADMIN and admins <= 1:
            print('不能降级最后一个管理员'); return 1
        st.update_user(row['id'], role=args.role)
    elif args.cmd == 'del':
        if row['role'] == ROLE_ADMIN and admins <= 1:
            print('不能删除最后一个管理员'); return 1
        st.delete_user(row['id'])
    print('完成'); return 0


if __name__ == '__main__':
    sys.exit(main())
