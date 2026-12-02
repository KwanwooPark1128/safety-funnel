% File: template/style.cls
% Lightweight scientific article / report class based on KOMA-Script scrartcl.
% Copied unchanged from the team report template.
%
\NeedsTeXFormat{LaTeX2e}
\ProvidesClass{template/style}[2026/11/30 v1.0 Lightweight report class]


% .:: Class options
% ----------------------------------------------------------------------------

\newcommand{\@tpl@lang}{english}
\newcommand{\@tpl@and}{and}
\newcommand{\@tpl@font}{libertine}

\DeclareOption{english}{%
  \renewcommand{\@tpl@lang}{english}%
  \renewcommand{\@tpl@and}{and}%
}
\DeclareOption{german}{%
  \renewcommand{\@tpl@lang}{ngerman}%
  \renewcommand{\@tpl@and}{und}%
}
\DeclareOption{ngerman}{%
  \renewcommand{\@tpl@lang}{ngerman}%
  \renewcommand{\@tpl@and}{und}%
}
\DeclareOption{font=helvet}{\renewcommand{\@tpl@font}{helvet}}
\DeclareOption{font=times}{\renewcommand{\@tpl@font}{times}}
\DeclareOption{font=palatino}{\renewcommand{\@tpl@font}{palatino}}
\DeclareOption{font=libertine}{\renewcommand{\@tpl@font}{libertine}}

\PassOptionsToClass{a4paper,11pt,bibliography=totoc,numbers=noenddot}{scrartcl}
\DeclareOption*{\PassOptionsToClass{\CurrentOption}{scrartcl}}
\ProcessOptions\relax

\LoadClass{scrartcl}


% .:: Required packages
% ----------------------------------------------------------------------------

\RequirePackage[T1]{fontenc}
\expandafter\RequirePackage\expandafter[\@tpl@lang]{babel}
\RequirePackage{etoolbox}
\RequirePackage{graphicx}
\RequirePackage[absolute,overlay]{textpos}
\RequirePackage[table]{xcolor}
\RequirePackage{geometry}
\RequirePackage{scrlayer-scrpage}
\RequirePackage{caption}
\RequirePackage{subcaption}
\RequirePackage{placeins}
\RequirePackage{tcolorbox}
\RequirePackage[hidelinks,breaklinks]{hyperref}


% .:: Colors
% ----------------------------------------------------------------------------

\newcommand{\setPrimaryColor}[1]{%
  \definecolor{PrimaryColor}{HTML}{#1}%
}
\setPrimaryColor{003380}


% .:: Fonts
% ----------------------------------------------------------------------------

\ifdefstring{\@tpl@font}{helvet}{%
  \RequirePackage{lmodern}%
  \RequirePackage[scaled]{helvet}%
  \RequirePackage[scale=1.10]{newtxtt}%
  \renewcommand{\familydefault}{\sfdefault}%
  \RequirePackage{amsmath,amsfonts,amssymb,upgreek}%
}{}
\ifdefstring{\@tpl@font}{times}{%
  \RequirePackage[largesc]{newtxtext}%
  \RequirePackage[scale=1.06]{newtxtt}%
  \RequirePackage[bigdelims,varbb]{newtxmath}%
}{}
\ifdefstring{\@tpl@font}{palatino}{%
  \RequirePackage[largesc]{newpxtext}%
  \RequirePackage[scale=1.06]{newtxtt}%
  \RequirePackage[bigdelims,varbb]{newpxmath}%
}{}
\ifdefstring{\@tpl@font}{libertine}{%
  \RequirePackage{libertine}%
  \RequirePackage[scaled=0.92]{helvet}%
  \RequirePackage[scale=1.04]{newtxtt}%
  \RequirePackage[libertine,bigdelims,varbb]{newtxmath}%
}{}

\setkomafont{title}{\sffamily\LARGE\bfseries}
\setkomafont{subtitle}{\sffamily\large\mdseries}
\setkomafont{author}{\sffamily\large\bfseries\textcolor{PrimaryColor}}
\newkomafont{affiliation}{\sffamily\small\mdseries}
\setkomafont{date}{\sffamily\footnotesize\mdseries}
\setkomafont{disposition}{\sffamily\bfseries}
\setkomafont{pagehead}{\sffamily\upshape\small\mdseries}
\setkomafont{pagenumber}{\sffamily\upshape\small\mdseries}

\renewcommand\UrlFont{\normalfont}

% Avoid widows and orphans
\widowpenalty=10000
\clubpenalty=10000
\displaywidowpenalty=10000


% .:: Page layout, header, and footer
% ----------------------------------------------------------------------------

\setlength{\columnsep}{5mm}
\geometry{
  a4paper,
  top=30mm, bottom=20mm,
  inner=20mm, outer=20mm,
  head=10mm, headsep=10mm,
  foot=10mm,
}
\setlength{\footheight}{\baselineskip}

% Configurable title-page header (up to 3 lines) and logo
\newcommand{\@tpl@header@one}{Seoul National University}
\newcommand{\@tpl@header@two}{Department of Aerospace Engineering}
\newcommand{\@tpl@header@three}{}
\newcommand{\@tpl@logofile}{snu_logo.png}
\newcommand{\@tpl@logoheight}{2cm}

\newcommand{\headerLineOne}[1]{\renewcommand{\@tpl@header@one}{#1}}
\newcommand{\headerLineTwo}[1]{\renewcommand{\@tpl@header@two}{#1}}
\newcommand{\headerLineThree}[1]{\renewcommand{\@tpl@header@three}{#1}}
\newcommand{\setLogoFile}[1]{\renewcommand{\@tpl@logofile}{#1}}
\newcommand{\setLogoHeight}[1]{\renewcommand{\@tpl@logoheight}{#1}}

% Load user settings from template/settings.tex (if present)
\InputIfFileExists{template/settings.tex}{}{\InputIfFileExists{settings.tex}{}{}}

\newcommand{\@tpl@header}{%
  \raisebox{-0.3\baselineskip}{\smash{%
    \resizebox{!}{10mm}{\parbox[b]{.5\textwidth}{%
      \fontfamily{phv}\selectfont\upshape\color{PrimaryColor}%
      \leavevmode\rlap{\@tpl@header@one}{\phantom{University}}\\%
      \rlap{\@tpl@header@two}{\phantom{University}}\\%
      \rlap{\@tpl@header@three}{\phantom{University}}%
    }}%
  }}%
  \hfill%
  \ifdefempty{\@tpl@logofile}{}{%
    \begin{textblock*}{2cm}(17cm,1cm)%
      \includegraphics[height=\@tpl@logoheight]{fig/resources/\@tpl@logofile}%
    \end{textblock*}%
  }%
}

\clearpairofpagestyles
\ofoot*{\pagemark}
\pagestyle{scrheadings}

\defpagestyle{reporttitlepage}{%
  {\@tpl@header}{\@tpl@header}{\@tpl@header}%
}{%
  {\usekomafont{pagenumber}\pagemark\hfill}%
  {\hfill\usekomafont{pagenumber}\pagemark}%
  {\hfill\usekomafont{pagenumber}\pagemark}%
}
\renewcommand{\titlepagestyle}{reporttitlepage}


% .:: Captions
% ----------------------------------------------------------------------------

\KOMAoptions{captions=tableheading}
\captionsetup{
  format=plain,
  font={small},
  justification=justified,
  labelfont={small,bf},
  labelsep=space,
}
\captionsetup[table]{position=above}
\captionsetup[lstlisting]{position=above, singlelinecheck=off}


% .:: Callout boxes & inline highlight
% ----------------------------------------------------------------------------

\newtcolorbox{InfoBox}[2][PrimaryColor]{%
  sharp corners,
  boxrule=1mm, boxsep=1mm,
  left=2mm, right=2mm, top=2mm, bottom=2mm,
  fonttitle=\sffamily\bfseries\large,
  colframe=#1, colbacktitle=#1, coltitle=white,
  colback=white, coltext=black,
  title=#2,
}

\newtcolorbox{InfoBoxFill}[2][PrimaryColor]{%
  sharp corners,
  boxrule=0mm, boxsep=1mm,
  left=2mm, right=2mm, top=2mm, bottom=2mm,
  fonttitle=\sffamily\bfseries,
  colframe=#1, colbacktitle=#1!20, coltitle=#1,
  colback=#1!20, coltext=black,
  title=#2,
}

\newtcbox{\highlight}[1][PrimaryColor]{%
  sharp corners, on line,
  boxrule=0pt, boxsep=0pt,
  left=1.5pt, right=1.5pt, top=1.5pt, bottom=1.5pt,
  toprule=1.5pt, bottomrule=1.5pt,
  colframe=#1, colback=#1!20,
}


% .:: Authors and title block
% ----------------------------------------------------------------------------

\newcounter{@tpl@authorcount}
\newcount\@tpl@i
\newcommand{\@tpl@pdfauthors}{}
\newcommand{\@tpl@affil}{}
\newcommand{\@tpl@email}{}

\renewcommand{\author}[1]{%
  \stepcounter{@tpl@authorcount}%
  \csdef{@tpl@author@\the@tpl@authorcount}{#1}%
  \ifnumequal{\value{@tpl@authorcount}}{1}{%
    \appto\@tpl@pdfauthors{#1}%
  }{%
    \appto\@tpl@pdfauthors{, #1}%
  }%
}

\newcommand{\affil}[1]{%
  \ifdefempty{\@tpl@affil}{\def\@tpl@affil{#1}}{\appto\@tpl@affil{\\#1}}%
}

\newcommand{\email}[1]{%
  \ifdefempty{\@tpl@email}{\def\@tpl@email{\href{mailto:#1}{#1}}}{%
    \appto\@tpl@email{\\\href{mailto:#1}{#1}}}%
}

\renewcommand{\@author}{%
  \@tpl@i=1\relax
  \loop\ifnum\@tpl@i<\numexpr\value{@tpl@authorcount}+1\relax
    \mbox{\csuse{@tpl@author@\the\@tpl@i}}%
    \ifnum\@tpl@i<\value{@tpl@authorcount}%
      \ifnum\@tpl@i=\numexpr\value{@tpl@authorcount}-1\relax
        \ifnum\value{@tpl@authorcount}>2,\fi\ \@tpl@and\ %
      \else
        ,\ %
      \fi
    \fi
    \advance\@tpl@i by 1\relax
  \repeat
}

\renewcommand{\@maketitle}{%
  \newpage
  \begingroup
  \raggedright
  {\usekomafont{title}\@title\par}%
  \ifdefempty{\@subtitle}{}{%
    \vspace{.4em}%
    {\usekomafont{subtitle}\@subtitle\par}%
  }%
  \vspace{1.5em}%
  {\usekomafont{author}\@author\par}%
  \ifdefempty{\@tpl@affil}{}{%
    \vspace{.4em}%
    {\usekomafont{affiliation}\@tpl@affil\par}%
  }%
  \ifdefempty{\@tpl@email}{}{%
    \vspace{.25em}%
    {\usekomafont{affiliation}\@tpl@email\par}%
  }%
  \ifdefstring{\@date}{}{}{%
    \vspace{.25em}%
    {\usekomafont{date}\@date\par}%
  }%
  \vspace{1.5em}%
  \endgroup
  \FloatBarrier
}


% .:: Abstract
% ----------------------------------------------------------------------------

\renewenvironment{abstract}{%
  \fontfamily{phv}\selectfont
  \setlength{\parindent}{0mm}%
  \textcolor{PrimaryColor}{\textbf{\abstractname}}
  \normalfont\textcolor{black}{---}}{}


% .:: PDF metadata
% ----------------------------------------------------------------------------

\hypersetup{
  bookmarksnumbered = true,
  bookmarksopen = true,
  bookmarksopenlevel = 1,
  pdfpagemode = UseOutlines,
  pdfpagelayout = SinglePage,
}

\AtBeginDocument{%
  \def\@tpl@pdftitle@{\@title\ifdefempty{\@subtitle}{}{~-~\@subtitle}}%
  \hypersetup{
    pdftitle = {\@tpl@pdftitle@},
    pdfauthor = {\@tpl@pdfauthors},
    pdfcreator = {\@tpl@header@one},
  }%
}
