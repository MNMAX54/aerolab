//! Nombres et unités à la française : virgule décimale, espace fine insécable, signe moins typographique.

/// Espace fine insécable (milliers, unités, ponctuation haute).
pub const NNBSP: char = '\u{202F}';
const MINUS: char = '\u{2212}';
pub const MISSING: &str = "–";

/// Nombre avec un nombre fixe de décimales.
pub fn num(v: f64, decimals: usize) -> String {
    if !v.is_finite() {
        return MISSING.into();
    }
    let raw = format!("{:.*}", decimals, v.abs());
    let (int, frac) = raw.split_once('.').unwrap_or((&raw, ""));
    let mut out = String::new();
    if v < 0.0 && raw.bytes().any(|b| (b'1'..=b'9').contains(&b)) {
        out.push(MINUS);
    }
    for (i, c) in int.chars().enumerate() {
        // pas d'espace dans un nombre à quatre chiffres
        if i > 0 && int.len() > 4 && (int.len() - i).is_multiple_of(3) {
            out.push(NNBSP);
        }
        out.push(c);
    }
    if !frac.is_empty() {
        out.push(',');
        out.push_str(frac);
    }
    out
}

/// Décimales nécessaires pour montrer `digits` chiffres significatifs.
pub fn decimals_for(v: f64, digits: i32) -> usize {
    if v == 0.0 || !v.is_finite() {
        return (digits - 1).max(0) as usize;
    }
    // l'arrondi peut faire gagner un chiffre (9,996 -> 10,0)
    let magnitude = v.abs().log10().floor() as i32;
    let decimals = (digits - 1 - magnitude).max(0);
    let rounded = (v.abs() * 10f64.powi(decimals)).round() / 10f64.powi(decimals);
    (digits - 1 - rounded.log10().floor() as i32).clamp(0, 9) as usize
}

/// Nombre avec `digits` chiffres significatifs.
pub fn sig(v: f64, digits: i32) -> String {
    num(v, decimals_for(v, digits))
}

/// Incertitude : mêmes décimales que la valeur, ou « < 0,1 » si elle s'arrondirait à zéro.
pub fn margin(v: f64, decimals: usize) -> String {
    if v.is_finite() && v > 0.0 && v < 0.5 * 10f64.powi(-(decimals as i32)) {
        format!("<{NNBSP}{}", num(10f64.powi(-(decimals as i32)), decimals))
    } else {
        num(v, decimals)
    }
}

/// Comme [`num`], sans zéros inutiles à la fin.
pub fn trimmed(v: f64, max_decimals: usize) -> String {
    let s = num(v, max_decimals);
    if s.contains(',') { s.trim_end_matches('0').trim_end_matches(',').into() } else { s }
}

pub fn unit(value: impl std::fmt::Display, unit: &str) -> String {
    if unit.is_empty() { value.to_string() } else { format!("{value}{NNBSP}{unit}") }
}

/// Préfixe SI adapté : renvoie la valeur mise à l'échelle, l'unité, et le facteur appliqué.
pub fn prefixed(v: f64, base: &str) -> (f64, String, f64) {
    let a = v.abs();
    let (k, p) = match a {
        _ if a >= 1e9 => (1e-9, "G"),
        _ if a >= 1e6 => (1e-6, "M"),
        _ if a >= 1e4 => (1e-3, "k"),
        _ if a >= 0.1 || a == 0.0 || !a.is_finite() => (1.0, ""),
        _ if a >= 1e-4 => (1e3, "m"),
        _ => (1e6, "µ"),
    };
    (v * k, format!("{p}{base}"), k)
}

/// Force, pression... avec préfixe et trois chiffres significatifs.
pub fn si(v: f64, base: &str) -> String {
    let (x, u, _) = prefixed(v, base);
    unit(sig(x, 3), &u)
}

/// Longueur en mètres, écrite dans l'unité la plus lisible.
pub fn length(m: f64) -> String {
    let a = m.abs();
    if a >= 1.0 {
        unit(sig(m, 3), "m")
    } else if a >= 1e-4 || a == 0.0 {
        unit(trimmed(m * 1e3, decimals_for(m * 1e3, 3)), "mm")
    } else {
        unit(sig(m * 1e6, 3), "µm")
    }
}

/// Facteur et unité pour des cotes d'objet : millimètres jusqu'à 3 m.
pub fn metric(size: f64) -> (f64, &'static str) {
    if size >= 3.0 { (1.0, "m") } else { (1e3, "mm") }
}

/// Dimensions L × l × H dans une unité commune.
pub fn size3(s: [f64; 3]) -> String {
    let max = s.iter().fold(0.0f64, |a, b| a.max(*b));
    let (k, u) = metric(max);
    let d = if k == 1.0 { 2 } else { decimals_for(max * k, 3) };
    unit(s.map(|v| if k == 1.0 { num(v, d) } else { trimmed(v * k, d) }).join(&format!("{NNBSP}×{NNBSP}")), u)
}

pub fn duration(seconds: f64) -> String {
    if !seconds.is_finite() {
        return MISSING.into();
    }
    let s = seconds.max(0.0).round() as u64;
    match s {
        0..=59 => unit(s, "s"),
        60..=599 => format!("{}{NNBSP}min{NNBSP}{:02}", s / 60, (s % 60) / 10 * 10),
        600..=3599 => unit((s + 30) / 60, "min"),
        _ => format!("{}{NNBSP}h{NNBSP}{:02}", s / 3600, s % 3600 / 60),
    }
}

/// Grands comptes : « 1,6 million ».
pub fn count(n: f64) -> String {
    if n >= 0.95e6 {
        let m = n / 1e6;
        unit(sig(m, if m < 10.0 { 2 } else { 3 }), if m < 2.0 { "million" } else { "millions" })
    } else {
        num((n / 1000.0).round() * 1000.0, 0)
    }
}

pub fn bytes(n: f64) -> String {
    if n >= 1e9 { unit(num(n / 1e9, 1), "Go") } else { unit(num(n / 1e6, 0), "Mo") }
}

/// Lit un nombre saisi à la main : virgule ou point, espaces et unité tolérés.
pub fn parse(text: &str) -> Option<f64> {
    let t: String = text
        .chars()
        .filter(|c| !c.is_whitespace() && *c != NNBSP)
        .map(|c| match c {
            ',' => '.',
            MINUS | '–' => '-',
            c => c,
        })
        .collect();
    let end = t
        .char_indices()
        .find(|&(i, c)| !(c.is_ascii_digit() || c == '.' || ((c == '-' || c == '+') && i == 0)))
        .map_or(t.len(), |(i, _)| i);
    let rest = &t[end..];
    let (head, exponent) = match rest.strip_prefix(['e', 'E']).map(str::parse::<i32>) {
        Some(Ok(e)) => (&t[..end], e),
        _ => (&t[..end], 0),
    };
    head.parse::<f64>().ok().map(|v| v * 10f64.powi(exponent)).filter(|v| v.is_finite())
}

fn starts_with_unit(rest: &[char]) -> bool {
    let word: String = rest.iter().take_while(|c| c.is_alphabetic() || **c == '/').collect();
    matches!(
        word.as_str(),
        "mm" | "cm" | "m" | "m/s" | "km/h" | "N" | "Pa" | "kPa" | "MPa" | "GPa" | "kg" | "g" | "s" | "Hz" | "W"
    )
}

/// Texte prêt pour l'affichage : espace fine insécable devant la ponctuation haute, virgule entre chiffres.
/// Sert aux messages venus des modules de calcul, écrits avec des espaces ordinaires.
pub fn typo(text: &str) -> String {
    let c: Vec<char> = text.chars().collect();
    let mut out = String::with_capacity(text.len() + 8);
    for i in 0..c.len() {
        let next = c.get(i + 1).copied().unwrap_or(' ');
        let prev = if i > 0 { c[i - 1] } else { ' ' };
        let after = c.get(i + 2).copied().unwrap_or(' ');
        out.push(match c[i] {
            ' ' if matches!(next, ':' | ';' | '!' | '?' | '»' | '%') => NNBSP,
            ' ' if prev == '«' => NNBSP,
            ' ' if prev.is_ascii_digit() && starts_with_unit(&c[i + 1..]) => NNBSP,
            ' ' if prev.is_ascii_digit() && next.is_ascii_digit() && after.is_ascii_digit() => NNBSP,
            '.' if prev.is_ascii_digit() && next.is_ascii_digit() => ',',
            '\'' => '’',
            x => x,
        });
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn french_numbers() {
        assert_eq!(num(-1234.5, 1), "−1234,5");
        assert_eq!(num(1234567.0, 0), "1\u{202F}234\u{202F}567");
        assert_eq!(num(-0.001, 2), "0,00");
        assert_eq!(num(f64::NAN, 2), "–");
        assert_eq!(sig(9.996, 3), "10,0");
        assert_eq!(sig(0.012345, 3), "0,0123");
        assert_eq!(sig(45678.0, 3), "45\u{202F}678");
        assert_eq!(trimmed(2.50, 2), "2,5");
        assert_eq!((margin(0.021, 1), margin(0.31, 1)), ("<\u{202F}0,1".into(), "0,3".into()));
        assert_eq!(trimmed(100.0, 0), "100");
    }

    #[test]
    fn units_and_prefixes() {
        assert_eq!(si(12_340_000.0, "Pa"), "12,3\u{202F}MPa");
        assert_eq!(si(0.0123, "N"), "12,3\u{202F}mN");
        assert_eq!(length(0.2), "200\u{202F}mm");
        assert_eq!(length(0.0125), "12,5\u{202F}mm");
        assert_eq!(length(1.234), "1,23\u{202F}m");
        assert_eq!(size3([1.2, 0.25, 0.024]), "1200\u{202F}×\u{202F}250\u{202F}×\u{202F}24\u{202F}mm");
        assert_eq!(duration(45.2), "45\u{202F}s");
        assert_eq!(duration(3700.0), "1\u{202F}h\u{202F}01");
        assert_eq!(count(1_640_000.0), "1,6\u{202F}million");
    }

    #[test]
    fn typed_numbers() {
        assert_eq!(parse("12,5 m/s"), Some(12.5));
        assert_eq!(parse("−3.2°"), Some(-3.2));
        assert_eq!(parse("1 250"), Some(1250.0));
        assert_eq!(parse("2,5e3"), Some(2500.0));
        assert_eq!(parse("abc"), None);
        assert_eq!(parse(""), None);
    }

    #[test]
    fn messages_get_french_typography() {
        assert_eq!(typo("Mach 0.45 : l'air"), "Mach 0,45\u{202F}: l’air");
        assert_eq!(typo("(37.50 mm)"), "(37,50\u{202F}mm)");
        assert_eq!(typo("sous 200 000 environ"), "sous 200\u{202F}000 environ");
    }
}
