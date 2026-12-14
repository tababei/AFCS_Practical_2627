mdl = 'Controller_template_sec5';
io  = getlinio([mdl '/Your controller/Bode Plot']);
L   = linearize(mdl, io);

open_loop   = minreal(L);               % damper off
closed_loop = minreal(feedback(L,1));   % damper on

damp(open_loop)
damp(closed_loop)

figure
pzmap(open_loop, closed_loop)
sgrid
legend('Open loop','Closed loop')