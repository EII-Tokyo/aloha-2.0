1.创建conda环境（使用 Python 3.11，与 PyTorch 兼容）
conda create -n dataset-tools python=3.11

注意：不要使用 python=3.14，因为：
- Python 3.14 尚未发布
- PyTorch 不支持 Python 3.14
- 推荐使用 Python 3.11 或 3.12

2.激活conda环境
conda activate dataset-tools

3.安装dataset-tools
pip install dataset-tools

4.安装其他依赖
pip install -r requirements.txt

5.退出dataset-tools环境
conda deactivate

6.删除conda环境
conda remove -n dataset-tools --all

7.查看conda环境
conda env list

8.查看conda环境中的包
conda list

## 查看系统中所有 Python 环境（综合方法）

### 快速查找所有 Python 环境

# 1. 查看所有 conda 环境
conda env list
# 或
conda info --envs

# 2. 查找所有 venv/uv 虚拟环境（在用户目录和项目目录中）
find ~ -type d \( -name ".venv" -o -name "venv" -o -name "env" \) 2>/dev/null | head -20

# 3. 查找所有 Python 可执行文件
which -a python python3 python3.11 python3.12 2>/dev/null

# 4. 查看系统安装的所有 Python 版本
ls -la /usr/bin/python* 2>/dev/null
ls -la /usr/local/bin/python* 2>/dev/null

# 5. 查看 pyenv 管理的 Python 版本（如果安装了 pyenv）
pyenv versions 2>/dev/null || echo "pyenv 未安装"

# 6. 查看当前激活的环境
echo "当前 Python: $(which python 2>/dev/null || echo '未找到')"
echo "当前 Python3: $(which python3 2>/dev/null || echo '未找到')"
echo "虚拟环境: ${VIRTUAL_ENV:-未激活}"
echo "Conda 环境: ${CONDA_DEFAULT_ENV:-未激活}"

# 7. 一键查看所有环境（综合脚本）
cat << 'EOF'
#!/bin/bash
echo "=== Conda 环境 ==="
conda env list 2>/dev/null || echo "Conda 未安装或未初始化"

echo -e "\n=== 虚拟环境 (.venv/venv) ==="
find ~ -maxdepth 5 -type d \( -name ".venv" -o -name "venv" \) 2>/dev/null | while read dir; do
    echo "$dir"
    if [ -f "$dir/pyvenv.cfg" ]; then
        echo "  Python: $(grep 'base-prefix' "$dir/pyvenv.cfg" | cut -d'=' -f2 | xargs)"
    fi
done

echo -e "\n=== 系统 Python 版本 ==="
for py in python python3 python3.11 python3.12 python3.13; do
    if command -v $py &> /dev/null; then
        echo "$py: $(which $py) -> $($py --version 2>&1)"
    fi
done

echo -e "\n=== 当前环境信息 ==="
echo "Python: $(which python 2>/dev/null || echo '未找到')"
echo "Python3: $(which python3 2>/dev/null || echo '未找到')"
echo "虚拟环境: ${VIRTUAL_ENV:-未激活}"
echo "Conda 环境: ${CONDA_DEFAULT_ENV:-未激活}"
EOF

9.退出base环境
conda deactivate

## 其他环境管理方式

### 1. 查看 uv 虚拟环境

# 查看项目中的 uv 虚拟环境位置
ls -la .venv  # 在项目目录下查看

# 查看当前使用的 Python 路径（如果在 uv 环境中）
which python

# 查看 uv 环境中的包
uv pip list

# 查看 uv 项目信息
uv tree  # 显示依赖树

### 2. 查看 Python venv 虚拟环境

# 查找系统中的 venv 环境（通常在项目目录下的 .venv 或 venv 文件夹）
find ~ -type d -name ".venv" -o -name "venv" 2>/dev/null

# 查看当前激活的虚拟环境
echo $VIRTUAL_ENV

# 查看虚拟环境中的包（需要先激活环境）
source .venv/bin/activate  # 或 source venv/bin/activate
pip list

### 3. 查看系统 Python 环境

# 查看所有已安装的 Python 版本
ls /usr/bin/python*  # 或 which -a python3

# 查看系统 Python 中安装的包
pip list  # 在未激活任何虚拟环境时

# 查看特定 Python 版本的包
python3 -m pip list

# 查看 Python 路径
python -c "import sys; print('\n'.join(sys.path))"

### 4. 查看 Docker 环境

# 查看所有 Docker 容器
docker ps -a

# 查看所有 Docker 镜像
docker images

# 查看 Docker 容器中的环境
docker exec -it <container_name> /bin/bash
# 然后在容器内运行: pip list 或 conda env list

### 5. 查看当前激活的环境信息

# 查看当前 Python 路径
which python
which python3

# 查看当前 Python 版本
python --version
python3 --version

# 查看当前环境变量
env | grep -i python
env | grep -i virtual

# 查看已安装的包（适用于任何环境）
pip list
pip freeze  # 输出 requirements 格式

10.如果遇到包冲突问题，可以尝试：
# 使用 conda-forge 频道（通常有更多包版本）
conda create -n dataset-tools python=3.11 -c conda-forge

# 或者先创建环境，再安装包
conda create -n dataset-tools python=3.11
conda activate dataset-tools
conda install pytorch torchvision torchaudio -c pytorch
pip install dataset-tools