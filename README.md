# FeedbackLinearizationQuadcopter

Feedback Linearization of Quadcopter done for abstracting the quadcopter system dynamics. The approach is to split the dynamics into inner and outer loop dynamics and then connect together using the roll and pitch references from the outer loop to the inner loop. The envelope of operation is limited to regions where $$\text{arcsin}(x)\approx x$$. 

The implementation is tested on a square trajectory (MATLAB Script) and comparisons between the simplified linear model and the feedback linearized model with LQR controllers (SIMULINK). 
