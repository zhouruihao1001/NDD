function out = pcdownsample(pc, method, gridStep)
% Minimal Octave stand-in for MATLAB's pcdownsample(pc, 'gridAverage', step):
% voxel grid anchored at the cloud's minimum corner, one averaged point per occupied voxel.
  if ~strcmpi(method, 'gridAverage')
    error('pcdownsample shim: only ''gridAverage'' is supported');
  end
  P = pc.Location;
  P = P(all(isfinite(P), 2), :);
  vox = floor((P - min(P, [], 1)) ./ gridStep);
  [~, ~, grp] = unique(vox, 'rows');
  n = accumarray(grp, 1);
  avg = [accumarray(grp, P(:,1)), accumarray(grp, P(:,2)), accumarray(grp, P(:,3))] ./ n;
  out = struct('Location', avg);
end
