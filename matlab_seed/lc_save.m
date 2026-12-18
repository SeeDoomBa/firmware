function lc_save(lines, file)
%LC_SAVE  Write recorded lines to a file (keeps the raw data, re-run with 'files').
fid = fopen(file, 'w');
fprintf(fid, '%s\n', lines{:});
fclose(fid);
end
