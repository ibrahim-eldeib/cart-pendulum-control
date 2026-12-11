function out = pick(mask, tval, fval)
% PICK  Choose one of two values on a condition:  pick(cond, a, b) -> a if cond.
%
%   Used all over the trials to print 'yes'/'no' and 'ok'/'VIOLATED' inline
%   without breaking a fprintf into an if-block.
%
%   Octave has an equivalent builtin (merge, the Fortran MERGE intrinsic) but
%   MATLAB does not, so the trials call this instead of relying on either.
%   One definition, one code path, both interpreters.

    if numel(mask) ~= 1
        error('pick: this project only ever uses the scalar form');
    end
    if mask
        out = tval;
    else
        out = fval;
    end
end
