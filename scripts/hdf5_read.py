import h5py
import os
import glob

file_list = glob.glob('../aloha_data/aloha_stationary/4.round_bottom/*.hdf5')
save_dir = '../aloha_data/cut_data'

if not os.path.exists(save_dir):
    os.makedirs(save_dir)

def visit_h5(in_obj, out_obj) :
    for key in in_obj.keys():
        item = in_obj[key]
        if isinstance(item, h5py.Group):
            out_group = out_obj.create_group(key)
            visit_h5(item, out_group)
        elif isinstance(item, h5py.Dataset):

            data = item[:]
            if data.shape[0] > 50:
                new_data = data[:-50]
            else:
                new_data = data
            
            out_obj.create_dataset(key, data = new_data)
            print(f'写入数据集: {key}, shape: {new_data.shape}, dtype: {new_data.dtype}')
    return
for input_path in file_list:
    dir_name = os.path.basename(input_path)
    new_name = 'new_' + dir_name
    new_path = os.path.join(save_dir, new_name)
    with h5py.File(input_path, 'r') as fin, h5py.File(new_path, 'w') as fout:
        visit_h5(fin, fout)
        print(f'已处理并保存:{new_path}')

