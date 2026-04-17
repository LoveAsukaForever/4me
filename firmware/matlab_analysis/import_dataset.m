function out = import_dataset(path, varargin)
%IMPORT_DATASET 自动识别 .bag / .csv
[~, ~, ext] = fileparts(path);
ext = lower(ext);
if ext == ".bag"
    out = import_rosbag_to_mat(path, varargin{:});
    out.kind = 'bag';
else
    out = import_csv(path, varargin{:});
    out.kind = 'csv';
end
end
