function export_figs(figHandles, outDir, varargin)
%EXPORT_FIGS 批量导出图像（png + pdf）
% export_figs([f1 f2], fullfile(pwd,'figures'))

ip = inputParser;
addParameter(ip, 'formats', {'png', 'pdf'}, @iscell);
parse(ip, varargin{:});

if ~isfolder(outDir)
    mkdir(outDir);
end

formats = ip.Results.formats;
for i = 1:numel(figHandles)
    fh = figHandles(i);
    if ~isgraphics(fh) || ~strcmp(fh.Type, 'figure')
        continue
    end
    nm = fh.Name;
    if strlength(string(nm)) == 0
        nm = sprintf('figure_%d', i);
    end
    nm = matlab.lang.makeValidName(nm);
    for k = 1:numel(formats)
        ext = formats{k};
        outPath = fullfile(outDir, [nm, '.', ext]);
        try
            if exist('exportgraphics', 'file') == 2
                if strcmpi(ext, 'pdf')
                    exportgraphics(fh, outPath, 'ContentType', 'vector', 'BackgroundColor', 'white');
                else
                    exportgraphics(fh, outPath, 'Resolution', 200, 'BackgroundColor', 'white');
                end
            else
                saveas(fh, outPath);
            end
        catch
            try
                print(fh, outPath, '-dpng', '-r200');
            catch ME2
                warning('export_figs:SaveFail', '%s: %s', outPath, ME2.message);
            end
        end
    end
end
end
