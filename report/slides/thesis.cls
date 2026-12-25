%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% HCMUT 16:9 Beamer class (CO5115 - Advanced Algorithms)
% Supports both pdfLaTeX (Overleaf default, via vntex/vietnam) and XeLaTeX/LuaLaTeX.
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

\NeedsTeXFormat{LaTeX2e}
\ProvidesClass{thesis}[2026/12/25 v1.1 CO5115 HCMUT presentation class]

\LoadClass[aspectratio=169,10pt]{beamer}

\usetheme{Madrid}
\usefonttheme{structurebold}

% Vietnamese & fonts
\RequirePackage{iftex}
\ifPDFTeX
  \RequirePackage[utf8]{vietnam}
  \RequirePackage{lmodern}
\else
  \RequirePackage{fontspec}
  \IfFontExistsTF{TeX Gyre Heros}{%
    \setsansfont{TeX Gyre Heros}%
  }{%
    \setsansfont{Latin Modern Sans}%
  }
  \setmonofont{Latin Modern Mono}
\fi

% Graphics paths work whether compiled from report/slides/ (local) or report/ (Overleaf root)
\RequirePackage{graphicx}
\graphicspath{{Images/}{slides/Images/}{../figures/}{figures/}}

\RequirePackage{hyperref}
\pdfstringdefDisableCommands{\def\textsuperscript#1{#1}}

% Colors (HCMUT palette)
\RequirePackage{xcolor}
\definecolor{html-hcmut-0}{HTML}{1488D8}
\definecolor{html-hcmut-1}{HTML}{030391}
\definecolor{html-gray}{HTML}{5F6368}
\definecolor{html-red}{HTML}{C62828}
\definecolor{html-green}{HTML}{1B5E20}
\definecolor{html-lightazure}{HTML}{E8F3FC}

\usecolortheme[named=html-hcmut-0]{structure}
\setbeamercolor{title}{fg=html-hcmut-1}
\setbeamercolor{frametitle}{fg=white,bg=html-hcmut-0}
\setbeamercolor{block title}{fg=white,bg=html-hcmut-1}
\setbeamercolor{block body}{fg=black,bg=html-lightazure}

% One step smaller than the beamer defaults (\Large, \large): the content slides are dense
\setbeamerfont{frametitle}{size=\large}
\setbeamerfont{block title}{size=\small}

% Clean column subheading (keeps at most 1 highlight block per frame)
\newcommand{\colhead}[1]{%
  \par\noindent{\bfseries\color{html-hcmut-1}#1}\par\vspace{2pt}%
  {\color{html-hcmut-0}\hrule height 0.8pt}\vspace{0.35em}%
}

% Presenter name shown on every content slide (rubric requirement)
\newcommand{\insertpresenter}{Nhóm NMMB}
\newcommand{\presenter}[1]{\renewcommand{\insertpresenter}{#1}}

\setbeamertemplate{background canvas}{%
  \includegraphics[width=\paperwidth, height=\paperheight]{background.pdf}%
}
\setbeamertemplate{navigation symbols}{}
\setbeamertemplate{footline}{%
  \leavevmode\hbox{%
    \begin{beamercolorbox}[wd=.15\paperwidth, ht=2.4ex, dp=1ex, center]{author in head/foot}%
      \usebeamerfont{title in head/foot}\insertshorttitle
    \end{beamercolorbox}%
    \begin{beamercolorbox}[wd=.47\paperwidth, ht=2.4ex, dp=1ex, center]{title in head/foot}%
      \usebeamerfont{title in head/foot}\insertshortsubtitle
    \end{beamercolorbox}%
    \begin{beamercolorbox}[wd=.30\paperwidth, ht=2.4ex, dp=1ex, center]{date in head/foot}%
      \usebeamerfont{title in head/foot}\textbf{\insertpresenter}
    \end{beamercolorbox}%
    \begin{beamercolorbox}[wd=.08\paperwidth, ht=2.4ex, dp=1ex, center]{date in head/foot}%
      \usebeamerfont{title in head/foot}\insertframenumber/\inserttotalframenumber
    \end{beamercolorbox}}%
}

\title[CO5115 -- BTL]{Bài tập lớn Giải thuật Nâng cao (CO5115)}
\subtitle[Informed \& Batch Sampling-Based Planning]{Informed \& Batch Sampling-Based Planning}
\institute{Trường Đại học Bách khoa -- ĐHQG TP.HCM}
\date{Tháng 12/2026}

% Section transition frame
\AtBeginSection[]{%
  \begin{frame}{Nội dung trình bày}
    \tableofcontents[currentsection]
  \end{frame}
}

% Tables, math, algorithms
\RequirePackage{array}
\RequirePackage{booktabs}
\RequirePackage{multirow}
\RequirePackage{amsmath,amssymb,amsthm,mathtools}
\RequirePackage{algpseudocode}
\RequirePackage{url}

\algrenewcommand\algorithmicrequire{\textbf{Vào:}}
\algrenewcommand\algorithmicensure{\textbf{Ra:}}
% khung số dòng rộng cố định để các dòng từ 10 trở đi vẫn thẳng lề
\algrenewcommand\alglinenumber[1]{\makebox[1.2em][r]{\scriptsize #1:}}
\renewcommand*{\arraystretch}{1.15}

\AtBeginDocument{%
  \setlength{\abovedisplayskip}{0.35em}%
  \setlength{\belowdisplayskip}{0.35em}%
  \setlength{\leftmargini}{1.2em}%
  \setlength{\leftmarginii}{1.1em}%
}
