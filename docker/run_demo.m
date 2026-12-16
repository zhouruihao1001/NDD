% Headless Octave runner for NDD_demo.m (NDD, IROS 2022).
%   octave --no-gui --no-window-system docker/run_demo.m        (from the repository root)
% Runs the upstream demo unchanged except for its Windows-style data path, then
%  - compares the bundled KITTI 08 reverse-loop pair (scans 1684 / 209) with non-loop scans from
%    KITTI 00 (folder $NDD_NEG_DIR, default /opt/ndd_negatives; fetched by the Dockerfile),
%  - checks rotation invariance (scan 1684 against yaw-rotated copies of itself),
%  - reports the pair against the paper's loop threshold (similarity 0.65, Sec. V-A).
% PASS = loop pair scores above every non-loop pair by a margin of 0.1 and every rotated copy
% scores above 0.65. Outputs (descriptor image) go to $NDD_OUT, or to a fresh temporary directory.

1;
ndd_repo = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(ndd_repo, 'docker', 'octave_shims'), '-end');
addpath(genpath(fullfile(ndd_repo, 'src')));
warning('off', 'Octave:gnuplot-graphics');
graphics_toolkit('gnuplot');
set(0, 'defaultfigurevisible', 'off');
ndd_out = getenv('NDD_OUT');
if isempty(ndd_out)
  ndd_out = tempname();
end
mkdir(ndd_out);
setenv('NDD_OUT', ndd_out);

% Upstream script uses data_dir = '.\data\' (Windows); write a Linux copy to the output dir.
% (Octave's run() changes into the script's folder, so the data path is made absolute and src/
% is added to the path above.)
src = fileread(fullfile(ndd_repo, 'NDD_demo.m'));
src = strrep(src, '''.\data\''', ['''' fullfile(ndd_repo, 'data') '/''']);
fid = fopen(fullfile(ndd_out, 'NDD_demo_linux.m'), 'w'); fputs(fid, src); fclose(fid);

cd(ndd_repo);
printf('[demo] running NDD_demo.m (KITTI 08 scans 001684 vs 000209, N_s=60, N_r=20, range=80 m)\n');
run(fullfile(getenv('NDD_OUT'), 'NDD_demo_linux.m'));

% --- everything below runs after the demo's own "clear" ---
ndd_out = getenv('NDD_OUT');
cm = viridis(256);
img_idx = round(min(max(img_ndd / 6, 0), 1) * 255) + 1;  % same colour range as caxis([0, 6])
imwrite(ind2rgb(kron(img_idx, ones(8)), cm), fullfile(ndd_out, 'ndd_000209.png'));
printf('[demo] NDD descriptor size: %s (rings x sectors x {entropy,score})\n', mat2str(size(NDD1)));
printf('[demo] NDD   similarity 1684 vs 209 = %.4f  distance = %.4f\n', NDD_sim, NDD_dist);
printf('[demo] NDD-P (1-scale, score only) similarity 1684 vs 209 = %.4f\n', NDD_P_sim);

PAPER_THRES = 0.65;  % loop closure threshold on NDD similarity, paper Sec. V-A
printf('[demo] paper threshold %.2f: NDD %s, NDD-P %s\n', PAPER_THRES, ...
       merge(NDD_sim > PAPER_THRES, 'loop', 'no loop'), merge(NDD_P_sim > PAPER_THRES, 'loop', 'no loop'));

% Non-loop control: KITTI 00 scans (a different sequence, so never the same place).
neg_dir = getenv('NDD_NEG_DIR');
if isempty(neg_dir)
  neg_dir = '/opt/ndd_negatives';
end
neg_files = dir(fullfile(neg_dir, '*.bin'));
neg_sim = zeros(1, numel(neg_files));
for k = 1:numel(neg_files)
  dq = NDD(readBin(fullfile(neg_dir, neg_files(k).name)), N_s, N_r, range);
  neg_sim(k) = max(corr_sim(NDD1, dq), corr_sim(NDD2, dq));
  printf('[demo] non-loop KITTI 00 %s vs KITTI 08 1684/209: max similarity = %.4f\n', ...
         neg_files(k).name, neg_sim(k));
end

% Rotation-invariance check: yaw-rotate scan 1684 and compare it with the original.
yaws = [45 90 180 270];
rot_sim = zeros(size(yaws));
for k = 1:numel(yaws)
  a = yaws(k) * pi / 180;
  Rz = [cos(a) -sin(a) 0; sin(a) cos(a) 0; 0 0 1];
  rotated = pointCloud(ptcloud1.Location * Rz');
  rot_sim(k) = corr_sim(NDD1, NDD(rotated, N_s, N_r, range));
  printf('[demo] scan 1684 vs itself rotated %3d deg: similarity = %.4f\n', yaws(k), rot_sim(k));
end

if isempty(neg_sim)
  printf('[demo] no non-loop scans found in %s\n', neg_dir);
  sep_ok = false;
else
  sep_ok = NDD_sim > max(neg_sim) + 0.1;
end
rot_ok = all(rot_sim > PAPER_THRES);
printf('[demo] loop pair %.4f vs best non-loop %.4f: separated = %d\n', NDD_sim, max([neg_sim 0]), sep_ok);
printf('[demo] rotated copies above %.2f: %d\n', PAPER_THRES, rot_ok);
printf('[demo] descriptor image: %s\n', fullfile(ndd_out, 'ndd_000209.png'));
if sep_ok && rot_ok
  printf('[demo] RESULT: PASS\n');
else
  printf('[demo] RESULT: FAIL\n');
  exit(1);
end
