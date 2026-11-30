# 包签名密钥

- `private.pem` — RSA 私钥（构建机，**严禁泄露**）
- `public.pem`  — RSA 公钥（随部署脚本分发，供 update.sh 校验）

## 初始化

首次使用运行：

```bash
cd v2.0
python build.py --init-keys
```

## 安全提示

- `private.pem` 随仓库入库（与本仓库既有约定一致），仅限内部流转，**切勿外发**
- 丢失私钥后旧包无法签验，需重新打包
