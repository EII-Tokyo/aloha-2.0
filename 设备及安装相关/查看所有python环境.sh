#!/bin/bash
# 查看系统中所有 Python 环境的脚本

echo "=========================================="
echo "         Python 环境查看工具"
echo "=========================================="

echo -e "\n【1. Conda 环境】"
if command -v conda &> /dev/null; then
    conda env list
else
    echo "  Conda 未安装或未初始化"
fi

echo -e "\n【2. 虚拟环境 (.venv/venv)】"
venv_count=0
find ~ -maxdepth 5 -type d \( -name ".venv" -o -name "venv" \) 2>/dev/null | while read dir; do
    venv_count=$((venv_count + 1))
    echo "  $dir"
    if [ -f "$dir/pyvenv.cfg" ]; then
        python_version=$(grep 'version' "$dir/pyvenv.cfg" 2>/dev/null | head -1 | cut -d'=' -f2 | xargs)
        if [ -n "$python_version" ]; then
            echo "    Python 版本: $python_version"
        fi
    fi
done
if [ $venv_count -eq 0 ]; then
    echo "  未找到虚拟环境"
fi

echo -e "\n【3. 系统 Python 版本】"
for py in python python3 python3.11 python3.12 python3.13; do
    if command -v $py &> /dev/null; then
        version=$($py --version 2>&1)
        path=$(which $py)
        echo "  $py: $version"
        echo "    路径: $path"
    fi
done

echo -e "\n【4. Pyenv 环境（如果已安装）】"
if command -v pyenv &> /dev/null; then
    pyenv versions
else
    echo "  Pyenv 未安装"
fi

echo -e "\n【5. 当前激活的环境】"
echo "  当前 Python: $(which python 2>/dev/null || echo '未找到')"
echo "  当前 Python3: $(which python3 2>/dev/null || echo '未找到')"
if [ -n "$VIRTUAL_ENV" ]; then
    echo "  虚拟环境: $VIRTUAL_ENV (已激活)"
else
    echo "  虚拟环境: 未激活"
fi
if [ -n "$CONDA_DEFAULT_ENV" ]; then
    echo "  Conda 环境: $CONDA_DEFAULT_ENV (已激活)"
else
    echo "  Conda 环境: 未激活"
fi

echo -e "\n【6. 项目中的 uv 环境】"
if [ -d "/home/eii/openpi0.5-rtc/.venv" ]; then
    echo "  /home/eii/openpi0.5-rtc/.venv (openpi 项目)"
fi
if [ -d "/home/eii/aloha-2.0/.venv" ]; then
    echo "  /home/eii/aloha-2.0/.venv (aloha 项目)"
fi

echo -e "\n=========================================="
echo "查看完成！"
echo "=========================================="
