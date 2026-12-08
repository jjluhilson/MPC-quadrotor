function [Dt,Et,bt]=genStageConstraints(A,B,D,cl,ch,ul,uh)
[n,m] = size(B);
Dt = [D*A; -D*A; zeros(2*m,n)];
Et = [D*B; -D*B; eye(m); -eye(m)];
bt = [ch; -cl; uh; -ul];
end