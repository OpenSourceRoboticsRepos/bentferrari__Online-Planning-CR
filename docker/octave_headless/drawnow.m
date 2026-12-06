function drawnow(varargin)
% Headless replication: the per-frame animation refresh drawnow() is a no-op; calls with
% arguments (used internally by print() with the gnuplot toolkit) go to the built-in.
  if nargin > 0, builtin('drawnow', varargin{:}); end
end
