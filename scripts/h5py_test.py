import h5py
import numpy as np
import os
import glob

file_list = glob.glob('../aloha_data/aloha_stationary/1.twist_many+looking/*.hdf5')

input_path = '../aloha_data/feature.hdf5'
save_dir = '../aloha_data/cut_data'


def make_save_path(input_path, save_dir, suffix='', prefix = 'new_', ext=''):
    dir_name = os.path.basename(input_path)
    dir_path = os.path.dirname(input_path)
    name, old_ext = os.path.splitext(dir_name)
    ext = ext if ext else old_ext
    new_name = prefix + name + suffix + ext
    save_path = os.path.join(save_dir, new_name)
    return save_path


def cut_h5py(file_path):
    cut_dict = {}
    with h5py.File(file_path, 'r') as fin:
        def recurse_group(group, prefix = ''):
            for key in group:
                if isinstance(group[key], h5py.Group):
                    full_path = f"{prefix}/{key}" if prefix else key
                    recurse_group(group[key])
                elif isinstance(group[key], h5py.Dataset):
                    data = group[key]
                    full_path = f"{prefix}/{key}" if prefix else key
                    if data.shape[0] > 50:
                        new_data = data[:-50]
                    else: new_data = data
                    cut_dict[full_path] = new_data
    return cut_dict

for input_path in file_list:
    new_path = make_save_path(input_path, save_dir, suffix='', prefix = 'new_', ext='')
    cut_dict = cut_h5py(input_path)
    with h5py.File(new_path, 'w') as fout:
        for path, data in cut_dict.items():
            fout.create_dataset(path,data=data)