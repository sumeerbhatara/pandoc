---
title:    Kalman Filter
subtitle: A short tutorial
author:   Sumeer Bhatara
date:     March 2020
---

# Discrete time system
\begin{align*}
    x_k &= F_{k-1}x_{k-1}+G_{k-1}u_{k-1}+w_{k-1} \\
    y_k &= H_kx_k + v_k
\end{align*}

The noise processes ${w_k}$ and ${v_k}$ are white, zero-mean, uncorrelated and
have known covariances $Q_k$ and $R_k$
\begin{eqnarray*}
    w_k &\sim& (0, Q_k) \\
    v_k &\sim& (0, R_k) \\
	E[w_kw_j^T] &=& Q_k\delta_{k-j}; \quad E[v_kv_j^T] = R_k\delta_{k-j}; \quad E[v_kw_k^T] = 0
\end{eqnarray*}
Goal is to estimate $x_k$ based on system dynamics and noisy measurements
${y_k}$

<!--
# Notations
\fontsize{6pt}{7.2}\selectfont
\begin{table}
    \smallskip
    \begin{tabular}{@{}lL{5cm}l@{}}
	    \toprule
        $x_k$ & state vector & $n\times 1$ \\ \midrule
        $F_{k-1}$ & state transition matrix & $n \times n$ \\ \midrule
        $G_{k-1}$ & input gain & $n \times p$ \\ \midrule
        $u_{k-1}$ & input vector & $n \times p$ \\ \midrule
        $w_{k-1}$ & process noise & $n \times 1$ \\ \midrule
		$y_k$ & measurement vector & $m \times 1$ \\ \midrule
		$H_k$ & connection between measurement and state vector & $m \times n$ \\ \midrule
		$w_k$ & measurement noise & $m \times 1$ \\ \midrule
		$Q_k$ & process noise covariance & $n \times n$ \\ \midrule
		$R_k$ & measurement noise covariance & $m \times m$ \\ \midrule
		$P_k$ & estimation error covariance & $n \times n$ \\ \midrule
		$K_k$ & Kalman filter gain & $n \times m$ \\ \midrule
		$y_k - H_k\hat{x}_k^-$ & innovation & $m \times 1$ \\
	    \bottomrule
    \end{tabular}
\end{table}
-->

# Notations
\fontsize{9pt}{9.6}\selectfont
\renewcommand*{\arraystretch}{1.3}

  ---------------------------------------------------------------------------------
  Variable                 Description                               Dimension
  -----------------------  ----------------------------------------- --------------
  $x_k$                    state vector                              $n\times 1$

  $F_{k-1}$                state transition matrix                   $n \times n$

  $G_{k-1}$                input gain                                $n \times p$

  $u_{k-1}$                input vector                              $n \times p$

  $w_{k-1}$                process noise                             $n \times 1$

  $y_k$                    measurement vector                        $m \times 1$

  $H_k$                    connection between measurement and state  $m \times n$ 
                           vector

  $w_k$                    measurement noise                         $m \times 1$

  $Q_k$                    process noise covariance                  $n \times n$

  $R_k$                    measurement noise covariance              $m \times m$

  $P_k$                    estimation error covariance               $n \times n$

  $K_k$                    Kalman filter gain                        $n \times m$

  $y_k - H_k\hat{x}_k^-$   innovation                                $m \times 1$
  -----------------------  ----------------------------------------- --------------

# Notations .. contd
\begin{align*}
    \begin{aligned}
        x_k^+ &= E[x_k|y_1,y_2,\cdots,y_k] \\ 
        x_k^- &= E[x_k|y_1,y_2,\cdots,y_{k-1}] 
    \end{aligned}
	&&
	\begin{aligned}
	    & \text{a posteriori estimate} \\
		& \text{a priori estimate}
	\end{aligned}
\end{align*}

<!--
![](images/apriori_aposterioori_estimate_timeline.png "test")
-->

```{=latex}
\begin{center}
    \includegraphics[scale=0.5]{images/apriori_aposterioori_estimate_timeline.png}
\end{center}
```

$P_k$ is the covariance of the estimation error

\begin{eqnarray*}
    P_k^- &=& E[(x_k - \hat{x}_k^-)(x_k - \hat{x}_k^-)^T] \\
    P_k^+ &=& E[(x_k - \hat{x}_k^+)(x_k - \hat{x}_k^+)^T] \\
\end{eqnarray*}

# Update equations
\fontsize{10pt}{14}\selectfont
1. Initialization
\begin{eqnarray*}
    \hat{x}_0^+ &=& E(x_0) \\
	P_0^+       &=& E[(x_0 - \hat{x}_0^+)(x_0 - \hat{x}_0^+)^T]
\end{eqnarray*}

2. Iterations for $k = 1, 2, \cdots$ Input: $(\hat{x}_{k-1}^+, P_{k-1}^+, u_{k-1}, y_k)$
\begin{eqnarray*}
    \text{Prediction}\\
	\hat{x}_k^- &=& F_{k-1}\hat{x}_{k-1}^+ + G_{k-1}u_{k-1} \quad \text{a priori estimate} \\
    P_k^-       &=& F_{k-1}P_{k-1}^+F_{k-1}^T + Q_{k-1} \\
	\text{Correction}\\
	K_k         &=& P_k^-H_k^T(H_kP_k^-H_k^T + R)^{-1} \\ 
	\hat{x}_k^+ &=& \hat{x}_k^- + K_k(y_k - H_k\hat{x}_k^-) \quad \text{a posteriori estimate} \\
	P_k^+       &=& (I - K_kH_k)P_k^- \\
	\text{Output: } \hat{x}_k^+, P_k^+
\end{eqnarray*}

# Block diagram

\fontsize{10pt}{14}\selectfont
\begin{center}
    \begin{tikzpicture}[
        node distance = 4mm and 4mm,
        arr/.style = {very thick, -Latex},
        box/.style = {draw, semithick, fill=blue!20, 
                      minimum height=3.0em, minimum width=4.5em},
                      inner sep=0pt,
                      text width=5.5cm,
                      align=center,
        ]
        \coordinate (in);
        \node (a) [box, right=of in]       {Time update (Prediction)};
        \node (c) [box, below=-1pt of a]   {\begin{flushleft}
                                                \begin{enumerate}
                                                    \item Project the state ahead \\
                                                          $x_k^- = F\hat{x}_{k-1}^+ + Gu_k$\\
                                                    \item Project the covariance ahead\\
                                                          $P_k^- = FP_{k-1}F^T+Q$\\
														  \vspace{0.5mm}
                                                \end{enumerate}
                                            \end{flushleft}};
        \node (b) [box, right=of a]        {Measurement update (Correction)};
        \node (d) [box, below=-1pt of b]   {\begin{flushleft}
                                                \begin{enumerate}
                                                    \item Compute the Kalman gain \\
                                                          $K_k = P_k^-H^T(HP_k^-H^T+R)^{-1}$\\
                                                    \item Update the state estimate\\
                                                          $\hat{x}_k^+ = \hat{x}_k^- + K_k(y_k - H\hat{x}_k^-)$\\
                                                    \item Update the covariance\\
                                                          $P_k^+ = (I - K_kH)P_k^-$\\
														  \vspace{0.5mm}
                                                \end{enumerate}
                                            \end{flushleft}};
        
        \draw [arr] (a) to [out=60, in=120] (b);
        \draw [arr] (d) to [out=-120, in=-60] (c);

        \coordinate [below=1.5cm of c] (in2) {};
        
        \draw [arr] (in2) node [below=0.2cm] {Initial estimates $\hat{x}_0^-$ and $P_0^-$} to [out=90, in=-90] (c);
    \end{tikzpicture}
\end{center}

# Properties of Kalman filter
<!--
If the goal is to minimize the weighted two-norm of the expected value of the
estimation error $\tilde{x}_k$
\begin{equation*}
    \text{min} ~ \text{E}[\tilde{x}_k^T\text{S}_k\tilde{x}_k]
\end{equation*}
-->

- If ${w_k}$ and ${v_k}$ are Gaussian, zero-mean and uncorrelated then Kalman
  filter is the solution

- If ${w_k}$ and ${v_k}$ are zero-mean and uncorrelated then Kalman filter is
  the best linear solution

- If ${w_k}$ and ${v_k}$ are correlated or colored then Kalman filter can be
  modified to solve the problem

- For nonlinear systems, nonlinear Kalman filters approximate the solution to
  the problem

# Non Linear dynamic systems
\begin{tabular}{llll}
    \begin{tikzpicture}[
            node distance = 4mm and 4mm,
            arr/.style = {very thick, -Latex},
            box/.style = {draw, semithick, fill=blue!20, 
                          minimum height=3.0em, minimum width=4.5em},
                          %align=center,
            ]
        \node[inner sep=0] (image) at (0,0) {
               $\boxed{x_k = F_{k-1}x_{k-1}+G_{k-1}u_{k-1}+w_{k-1}}$
            };
        \draw[red,thick] (image.south east) -- (image.north west);
        \draw[red,thick] (image.north east) -- (image.south west);
        \draw[red,thick] (image.south west) rectangle (image.north east);
        \node (mod) [box, below=1cm of image] {$x_k = f(x_{k-1}, u_{k-1}) + w_{k-1}$};
        \draw[arr] (image) to [out=-90, in=90] (mod);
    \end{tikzpicture}
    &&&
    \begin{tikzpicture}[
            node distance = 4mm and 4mm,
            arr/.style = {very thick, -Latex},
            box/.style = {draw, semithick, fill=blue!20, 
                          minimum height=3.0em, minimum width=4.5em},
                          %align=center,
            ]
        \node[inner sep=0] (image) at (0,0) {
               $\boxed{y_k = H_kx_k + v_k}$
            };
        \draw[red,thick] (image.south east) -- (image.north west);
        \draw[red,thick] (image.north east) -- (image.south west);
        \draw[red,thick] (image.south west) rectangle (image.north east);
        \node (mod) [box, below=1cm of image] {$y_k = h(x_k) + v_k$};
        \draw[arr] (image) to [out=-90, in=90] (mod);
    \end{tikzpicture}
\end{tabular}

# Linearity assumption revisited

```{=latex}
\begin{center}
    \includegraphics[scale=0.4]{images/gaussian_linear_transform.png}
\end{center}
```

# Non linear function

```{=latex}
\begin{center}
    \includegraphics[scale=0.4]{images/gaussian_nonlinear_transform.png}
\end{center}
```
# Non Gaussian distributions
1. The non-linear functions lead to non-Gaussian distributions 
2. Kalman filter is not applicable anymore!

# EKF Linearization: First order Taylor expansion
* Prediction
    \begin{eqnarray*}
        f(x_{k-1}, u_{k-1}) &\approx& f(\hat{x}_{k-1}, u_{k-1}) + \frac{\partial f(\hat{x}_{k-1}, u_{k-1})}{\partial x_{k-1}} (x_{k-1} - \hat{x}_{k-1}) \\  
        f(x_{k-1}, u_{k-1}) &\approx& f(\hat{x}_{k-1}, u_{k-1}) + F_{k-1} (x_{k-1} - \hat{x}_{k-1})  
    \end{eqnarray*}
* Correction
    \begin{eqnarray*}
	    h(x_k) &\approx& h(\hat{x}_k) + \frac{\partial h(\hat{x}_k)}{\partial x_k} (x_k - \hat{x}_k) \\
	    h(x_k) &\approx& h(\hat{x}_k) + H_k (x_k - \hat{x}_k) \\
    \end{eqnarray*}

$F_{k-1} and H_k$ are Jacobian matrices

# Non linear transformation revisited
```{=latex}
\begin{center}
    \includegraphics[scale=0.4]{images/gaussian_nonlinear_transform2.png}
\end{center}
```

# Non linear transformation revisited
```{=latex}
\begin{center}
    \vspace{-0.5cm}
    \includegraphics[scale=0.4]{images/gaussian_nonlinear_transform3.png}
\end{center}
```
\vspace{-0.5cm}
\textcolor{blue}{Non linear transformation approximates mean and covariance well only of the
variance of the original variable is small!}

# Example
\begin{eqnarray*}
    x &=& \begin{bmatrix}x & y & \dot{x} & \dot{y}\end{bmatrix}^T \\
    y &=& \begin{bmatrix}\rho & \phi & \dot{\rho}\end{bmatrix}^T \\
    H &=& \begin{bmatrix}
              \sqrt{x^2 + y^2} \\
	          \text{atan}(y/x) \\
	    	  \frac{x\dot{x} + y\dot{y}}{\sqrt{x^2 + y^2}} \\
           \end{bmatrix} \\
	J_H &=& \begin{bmatrix}
	            \frac{x}{\sqrt{x^2+y^2}}                     & \frac{y}{\sqrt{x^2+y^2}}                     & 0                        & 0\\
				\frac{-y}{x^2+y^2}                           & \frac{x}{x^2+y^2}                            & 0                        & 0\\
				\frac{y(\dot{x}y-x\dot{y})}{(x^2+y^2)^{3/2}} & \frac{x(x\dot{y}-\dot{x}y)}{(x^2+y^2)^{3/2}} & \frac{x}{\sqrt{x^2+y^2}} & \frac{y}{\sqrt{x^2+y^2}}
	        \end{bmatrix}
\end{eqnarray*}

# Example
```{=latex}
\begin{center}
    \vspace{-0.5cm}
    \includegraphics[scale=0.4]{images/ex_x_y_positions.png}
\end{center}
```
Object moving with a fixed velocity in $x$ and $y$ directions. Radar placed at
origin and measures $\begin{bmatrix}\rho & \phi & \hat{rho}\end{bmatrix}^T$. EKF is
used to estimate the position of the object

# Process noise covariance matrix Q (Continuous white noise model)
<!--
\begin{equation*}
    \text{Acceleration changes continuously over time}
    Q = \int_0^{\Delta t} F(t)Q_c(t)F^T(t)dt
\end{equation*}
-->

\formule{$Q = \int_0^{\Delta t} F(t)Q_c(t)F^T(t)dt$}{Acceleration changes continuously over time}

With 
\begin{equation*}
   F(t) =
    \begin{bmatrix}
	    1 & 0 & \Delta t & 0 \\
        0 & 1 & 0 & \Delta t \\
		0 & 0 & 1 & 0 \\
		0 & 0 & 0 & 1 \\
    \end{bmatrix}
	\text{and}~Q_c(t) = 
	\begin{bmatrix}
	    0 & 0 & 0 & 0 \\
	    0 & 0 & 0 & 0 \\
	    0 & 0 & 1 & 0 \\
	    0 & 0 & 0 & 1 \\
	\end{bmatrix}\phi_s
\end{equation*}
$\phi_s$ is the spectral density of white noise
\begin{equation*}
   \text{state as}~x = 
   \begin{bmatrix}
       x & \dot{x} & y & \dot{y}
   \end{bmatrix}^T
    \text{then}~Q = 
    \begin{bmatrix}
	    \Delta t^3/3 & 0             & \Delta t^2/2 & 0            \\
		0            & \Delta t^3/3  & 0            & \Delta t^2/2 \\
		\Delta t^2/2 & 0             & \Delta t     & 0            \\
		0            & \Delta t^2/2  & 0            & \Delta t     \\
    \end{bmatrix}\phi_s
\end{equation*}

<!---
\begin{equation*}
    Q = G.G^T.\sigma_v^2
\end{equation*}

with $G = \begin{bmatrix}0.5dt^2 & 0.5dt^2 & dt & dt\end{bmatrix}^T$ and $\sigma_v$ 
as the acceleration process noise, which can be assumed for a vehicle to be 
$8.8 ~\mathrm{m/s^2}$, according to: Schubert, R., Adam, C., Obst, M., Mattern, N., 
Leonhardt, V., & Wanielik, G. (2011). [Empirical evaluation of vehicular models
for ego motion estimation]((http://ieeexplore.ieee.org/xpl/articleDetails.jsp?arnumber=5940526)).
2011 IEEE Intelligent Vehicles Symposium (IV)], 534–539. doi:10.1109/IVS.2011.5940526

\begin{equation*}
    \begin{bmatrix}
       0.25dt^4 & 0        & 0    & 0 \\
       0        & 0.25dt^4 & 0    & 0 \\
       0        & 0        & dt^2 & 0 \\
       0        & 0        & 0    & dt^2 \\
    \end{bmatrix}
\end{equation*}
--->

# Process noise covariance (Piecewise white noise model)

\formule{$Q = G.G^T.\sigma_a^2$}{Acceleration is constant for the duration of
                                     each time period but differs for each time period}

$G = \begin{bmatrix}\Delta t^2/2 & \Delta t^2/2 & \Delta t & \Delta t\end{bmatrix}^T$ 

\begin{equation*}
    Q = 
	\begin{bmatrix}
       \sigma_{a_x}^2\Delta t^4/4  & 0                            & \sigma_{a_x}^2 \Delta t^3/2   & 0 \\
       0                           & \sigma_{a_y}^2 \Delta t^4/4  & 0                             & \sigma_{a_y}^2\Delta t^3/2 \\
       \sigma_{a_x}^2\Delta t^3/2  & 0                            & \sigma_{a_x}^2\Delta t^2      & 0 \\
       0                           & \sigma_{a_y}^2\Delta t^3/2   & 0                             & \sigma_{a_y}^2\Delta t^2 \\
    \end{bmatrix}
\end{equation*}

$\sigma_{a_x}$ and $\sigma_{a_y}$ are the the acceleration process noise in each
of the $x$ and $y$ directions 

# Computing measurement noise covariance matrix R

\begin{eqnarray*}
    \text{var}(f_0)   &=& \frac{6}{(2\pi)^2 \mathrm{SNR_{Range}} \cdot N(N^2 - 1)} \\
	\text{var(Range)} &=& \frac{6}{(2\pi)^2 \mathrm{SNR_{Range}} \cdot (N^2 - 1)} \cdot N^2 \times R_{res}^2 \\
    && N ~\text{is number of range bins}
\end{eqnarray*}
\begin{eqnarray*}
    \text{var}(f_0)     &=& \frac{6}{(2\pi)^2 \mathrm{SNR_{Doppler}} \cdot N(N^2 - 1)} \\
	\text{var(Doppler)} &=& \frac{6}{(2\pi)^2 \mathrm{SNR_{Doppler}} \cdot (N^2 - 1)} \cdot N^2 \times v_{res}^2 \\
    && N ~\text{is number of doppler bins}
\end{eqnarray*}

# References
[1] Steven M Kay, *Fundamentals of Statistical Signal Processing: Estimation Theory*

[2] Dan Simon, *Optimal State Estimation: Kalman, $H_\infty$ and Nonlinear Approaches*

[3] Robert G. Brown, Patrick Y.C. Hwang, *Introduction to Random Signals and Applied Kalman Filtering*

[4] Sebastian Thrun, Wolfram Burgard, Dieter Fox, *Probobalistic Robotics*

---

# Intro: why using markup languages?
#### Facts
- LaTeX and HTML can be painful to write manually
- Hard to read and parse for a human, and need a learning time

#### Solution ?
- Use a **markup language as simple as possible**
- For many use, a lightweight markup language is enough:
    1. write *simple text* with light markup
    2. *convert* the text to PDF, LaTeX, HTML etc.
- Example: *Wikipedia* pages are not written in HTML ...

# Sample block
::: {.block}
### This is a box
And this text is in the box!
:::


