function [coeff, score, latent] = pca(X)
% Minimal Octave stand-in for MATLAB's pca (Statistics Toolbox): eigen-decomposition of the
% sample covariance, columns sorted by decreasing variance, sign fixed so that the
% largest-magnitude entry of each column is positive (MATLAB's convention).
  Xc = X - mean(X, 1);
  [V, D] = eig(cov(Xc));
  [latent, order] = sort(diag(D), 'descend');
  coeff = V(:, order);
  [~, imax] = max(abs(coeff), [], 1);
  sgn = sign(coeff(sub2ind(size(coeff), imax, 1:columns(coeff))));
  sgn(sgn == 0) = 1;
  coeff = coeff .* sgn;
  score = Xc * coeff;
end
