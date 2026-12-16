function pc = pointCloud(xyz)
% Minimal Octave stand-in for MATLAB's pointCloud (Computer Vision Toolbox).
% Only the Location property is used by NDD.
  pc = struct('Location', double(xyz));
end
