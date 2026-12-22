//! Line plots as SVG, shared by the studies that draw one
//! ([#23](https://github.com/MatthewK84/MJKPhysics/issues/23),
//! [#31](https://github.com/MatthewK84/MJKPhysics/issues/31)).
//!
//! Every number is written with a fixed count of decimals, so a plot is byte for byte the same on
//! every platform. No plot holds a blank line, which would end the HTML block in the book.

/// The categorical colors, the first slots of the book's palette, in order.
pub const COLORS: [&str; 5] = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac"];

/// The ink of labels, and of marks for measurements.
pub const TEXT: &str = "#191919";

/// The ink of tick labels, the axis and reference lines.
pub const SECONDARY: &str = "#666666";

const GRID: &str = "#e0e0e0";

/// How a line is drawn.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Style {
    /// The stroke color.
    pub color: &'static str,
    /// The dash pattern; empty for a solid line.
    pub dash: &'static str,
}

impl Style {
    /// A solid line.
    #[must_use]
    pub const fn solid(color: &'static str) -> Self {
        Self { color, dash: "" }
    }

    /// The dash attribute with its leading space, or nothing for a solid line.
    fn dashes(self) -> String {
        if self.dash.is_empty() {
            String::new()
        } else {
            format!(" stroke-dasharray=\"{}\"", self.dash)
        }
    }
}

/// The area lines are drawn in, in pixels, and the data ranges it spans.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Panel {
    /// The left edge.
    pub left: f64,
    /// The top edge.
    pub top: f64,
    /// The width.
    pub width: f64,
    /// The height.
    pub height: f64,
    /// The data at the left and right edges.
    pub x: (f64, f64),
    /// The data at the bottom and top edges.
    pub y: (f64, f64),
}

impl Panel {
    /// The pixel column of `value`.
    #[must_use]
    pub fn x_pixel(&self, value: f64) -> f64 {
        self.left + self.width * (value - self.x.0) / (self.x.1 - self.x.0)
    }

    /// The pixel row of `value`, held at the panel's edges.
    #[must_use]
    pub fn y_pixel(&self, value: f64) -> f64 {
        let held = value.clamp(self.y.0, self.y.1);
        self.top + self.height * (1.0 - (held - self.y.0) / (self.y.1 - self.y.0))
    }

    fn bottom(&self) -> f64 {
        self.top + self.height
    }

    /// The gridlines, the tick labels, the axis and its label.
    #[must_use]
    pub fn axes(&self, axes: &Axes<'_>) -> String {
        let right = self.left + self.width;
        let (left, bottom) = (self.left, self.bottom());
        let (x_decimals, y_decimals) = axes.decimals;
        let rows = axes.y_ticks.iter().map(|tick| {
            let y = self.y_pixel(*tick);
            format!(
                "<line x1=\"{left:.1}\" y1=\"{y:.1}\" x2=\"{right:.1}\" y2=\"{y:.1}\" \
                 stroke=\"{GRID}\"/>\n\
                 <text x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"end\" \
                 fill=\"{SECONDARY}\">{tick:.y_decimals$}</text>\n",
                left - 6.0,
                y + 4.0
            )
        });
        let columns = axes.x_ticks.iter().map(|tick| {
            format!(
                "<text x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"middle\" \
                 fill=\"{SECONDARY}\">{tick:.x_decimals$}</text>\n",
                self.x_pixel(*tick),
                bottom + 16.0
            )
        });
        let baseline = format!(
            "<line x1=\"{left:.1}\" y1=\"{bottom:.1}\" x2=\"{right:.1}\" y2=\"{bottom:.1}\" \
             stroke=\"{SECONDARY}\"/>\n\
             <text x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"middle\" fill=\"{TEXT}\">{}</text>\n",
            left + 0.5 * self.width,
            bottom + 34.0,
            axes.label
        );
        rows.chain(columns).chain([baseline]).collect()
    }

    /// A line through `points`.
    #[must_use]
    pub fn line(&self, points: &[(f64, f64)], style: Style) -> String {
        let path: Vec<String> = points
            .iter()
            .map(|(x, y)| format!("{:.1},{:.1}", self.x_pixel(*x), self.y_pixel(*y)))
            .collect();
        format!(
            "<polyline points=\"{}\" fill=\"none\" stroke=\"{}\" stroke-width=\"2\"{}/>\n",
            path.join(" "),
            style.color,
            style.dashes()
        )
    }

    /// A measured point with its uncertainty, a bar `half` up and down.
    #[must_use]
    pub fn measured(&self, (x, y): (f64, f64), half: f64) -> String {
        let column = self.x_pixel(x);
        format!(
            "<line x1=\"{column:.1}\" y1=\"{:.1}\" x2=\"{column:.1}\" y2=\"{:.1}\" \
             stroke=\"{TEXT}\"/>\n\
             <circle cx=\"{column:.1}\" cy=\"{:.1}\" r=\"4\" fill=\"{TEXT}\" stroke=\"#ffffff\"/>\n",
            self.y_pixel(y - half),
            self.y_pixel(y + half),
            self.y_pixel(y)
        )
    }
}

/// A panel's ticks and label.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Axes<'a> {
    /// The label under the horizontal axis.
    pub label: &'a str,
    /// The horizontal ticks.
    pub x_ticks: &'a [f64],
    /// The vertical ticks.
    pub y_ticks: &'a [f64],
    /// The decimals of the horizontal and the vertical tick labels.
    pub decimals: (usize, usize),
}

/// The legend, across the top: each name after a sample of its line, `step` pixels apart from
/// `left`.
#[must_use]
pub fn legend(entries: &[(&str, Style)], left: f64, step: f64) -> String {
    let parts: Vec<String> = (0_u32..)
        .zip(entries)
        .map(|(index, (name, style))| {
            let x = left + step * f64::from(index);
            format!(
                "<line x1=\"{x:.1}\" y1=\"20.0\" x2=\"{:.1}\" y2=\"20.0\" stroke=\"{}\" \
                 stroke-width=\"2\"{}/>\n\
                 <text x=\"{:.1}\" y=\"24.0\" fill=\"{TEXT}\">{name}</text>\n",
                x + 24.0,
                style.color,
                style.dashes(),
                x + 30.0
            )
        })
        .collect();
    parts.concat()
}

/// The legend's entry for measured points, at `x`.
#[must_use]
pub fn measured_key(name: &str, x: f64) -> String {
    format!(
        "<circle cx=\"{:.1}\" cy=\"20.0\" r=\"4\" fill=\"{TEXT}\" stroke=\"#ffffff\"/>\n\
         <text x=\"{:.1}\" y=\"24.0\" fill=\"{TEXT}\">{name}</text>\n",
        x + 12.0,
        x + 30.0
    )
}

/// A whole plot.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Figure<'a> {
    /// The width and height, in pixels.
    pub size: (f64, f64),
    /// What it shows, for screen readers.
    pub description: &'a str,
    /// The vertical label at the left, if any, and the pixel row it is centered on.
    pub y_label: Option<(&'a str, f64)>,
}

impl Figure<'_> {
    /// The figure around `body`: panels, lines and a legend.
    #[must_use]
    pub fn svg(&self, body: &str) -> String {
        let (width, height) = self.size;
        let y_label = self.y_label.map_or_else(String::new, |(label, row)| {
            format!(
                "<text x=\"14.0\" y=\"{row:.1}\" fill=\"{TEXT}\" \
                 transform=\"rotate(-90 14.0 {row:.1})\" text-anchor=\"middle\">{label}</text>\n"
            )
        });
        format!(
            "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 {width:.0} {height:.0}\" \
             width=\"{width:.0}\" font-family=\"sans-serif\" font-size=\"11\" role=\"img\" \
             aria-label=\"{}\">\n\
             <rect width=\"{width:.0}\" height=\"{height:.0}\" fill=\"#ffffff\"/>\n\
             {y_label}{body}</svg>\n",
            self.description
        )
    }
}
