"""IO工具类：文件读写、路径处理"""
import os
import numpy as np

def create_dir(dir_path):
    """创建目录（递归）"""
    dir_path = os.path.expanduser(dir_path)
    os.makedirs(dir_path, exist_ok=True)
    return dir_path

def save_npy(data, file_path):
    """保存numpy数组"""
    create_dir(os.path.dirname(file_path))
    np.save(file_path, data)

def load_npy(file_path):
    """加载numpy数组"""
    return np.load(file_path)

def save_txt(data, file_path):
    """保存文本文件"""
    create_dir(os.path.dirname(file_path))
    with open(file_path, 'w') as f:
        f.write(data)

def load_txt(file_path):
    """加载文本文件"""
    with open(file_path, 'r') as f:
        return f.read()