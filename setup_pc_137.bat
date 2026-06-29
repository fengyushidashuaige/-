@echo off
chcp 65001 >nul
echo ========================================
echo  Firefly 板子 137 网段 - PC 端一次性设置
echo  板子: 192.168.137.12  PC: 192.168.137.1
echo  请右键「以管理员身份运行」
echo ========================================
netsh interface ipv4 set address name="以太网" static 192.168.137.1 255.255.255.0
if errorlevel 1 (
  echo 失败：请确认网卡名称是「以太网」，或在「网络连接」里查看实际名称后修改本 bat
  pause
  exit /b 1
)
echo.
echo PC IP 已设置，正在 ping 板子...
ping -n 4 192.168.137.12
echo.
echo SSH: ssh firefly@192.168.137.12  密码 firefly
pause
