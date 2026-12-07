function varargout = ur16eAxisModel(varargin)
% Compatibility with the first UR16e-only study.
[varargout{1:nargout}] = urAxisModel(varargin{:});
end
