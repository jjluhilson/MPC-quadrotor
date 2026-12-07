function [ A,B,C,D] = genCraneODE(m,M,MR,r,g,Tx,Ty,U,Ts)
Ux=U;
Uy=U;
A = zeros(8,8);
A(1,2) = 1.0;
A(2,2) = -Tx/(M+MR);
A(2,5) = (g*m)/(M+MR);
A(3,4) = 1.0;
A(4,4) = -Ty/M;
A(4,7) = (g*m)/M;
A(5,6) = 1.0;
A(6,2) = Tx/(r*(M+MR));
A(6,5) = -(g*m+g*(M+MR))/(r*(M+MR));
A(7,8) = 1.0;
A(8,4) = Ty/(M*r);
A(8,7) = -(M*g+g*m)/(M*r);

B = zeros(8,2);
B(2,1) = Ux/(M+MR);
B(4,2) = Uy/M;
B(6,1) = -Ux/(r*(M+MR));
B(8,2) = -Uy/(M*r);

[n, mm]=size(B);
C=eye(n);
D=zeros(n,mm);
if Ts>0 % Sample the model with sample time Ts
    sysd=c2d(ss(A,B,C,D),Ts);
    A=sysd.A;
    B=sysd.B;
    C=sysd.C;
    D=sysd.D;
end
end