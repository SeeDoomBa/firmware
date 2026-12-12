function imu_record(port, seconds, filename)
%IMU_RECORD  Record imu_stream output to a CSV file (for long recordings).
%   imu_record("COM5", 1800, "still_30min.csv")
%   Writes in chunks, so long recordings don't fill memory.

s = serialport(port, 115200);
write(s, 'x', "char"); pause(0.2); flush(s);

fid = fopen(filename, "w");
closer = onCleanup(@() finish(s, fid));

write(s, 's', "char");
t0 = tic; last = 0;
while toc(t0) < seconds
    n = s.NumBytesAvailable;
    if n > 0
        fwrite(fid, read(s, n, "uint8"));
    end
    if toc(t0) - last >= 10
        last = toc(t0);
        fprintf("%4.0f / %d s\n", last, seconds);
    end
    pause(0.05);
end
fprintf("Done: %s\n", filename);
end

function finish(s, fid)
write(s, 'x', "char");
pause(0.3);
n = s.NumBytesAvailable;
if n > 0, fwrite(fid, read(s, n, "uint8")); end
fclose(fid);
end
