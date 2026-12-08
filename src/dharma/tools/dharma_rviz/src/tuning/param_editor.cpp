#include "dharma_rviz/tuning/param_editor.hpp"

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdint>
#include <vector>

#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QLineEdit>
#include <QPlainTextEdit>
#include <QSpinBox>

#include "dharma_rviz/common/format.hpp"
#include "dharma_rviz/common/yaml.hpp"

namespace dharma_rviz
{

namespace
{
using Type = rclcpp::ParameterType;

/// Widest a number editor grows: room for the value, the form keeps its name column.
constexpr int kSpinWidth = 170;

/// Range used when a double has no declared range: wide, but the value always fits.
double openLimit(double value) { return std::max(1e12, 10.0 * std::abs(value)); }

QWidget * doubleEditor(const ParamInfo & info, WheelGuard * guard, std::function<void()> on_edit)
{
  const double value = info.value.as_double();
  auto * spin = new QDoubleSpinBox;
  double low = -openLimit(value);
  double high = openLimit(value);
  if (!info.descriptor.floating_point_range.empty()) {
    low = info.descriptor.floating_point_range[0].from_value;
    high = info.descriptor.floating_point_range[0].to_value;
  }
  const double reference = value != 0.0 ? value : (high - low) / 10.0;
  const double step = stepFor(std::isfinite(reference) ? reference : 0.0);
  const int step_decimals = static_cast<int>(std::ceil(-std::log10(step)));
  spin->setDecimals(std::max({decimalsFor(value), decimalsFor(low), step_decimals}));
  spin->setRange(low, high);
  spin->setSingleStep(step);
  spin->setValue(value);
  spin->setKeyboardTracking(false);
  spin->setMaximumWidth(kSpinWidth);
  guard->guard(spin);
  QObject::connect(
    spin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), spin,
    [on_edit](double) { on_edit(); });
  return spin;
}

QWidget * integerEditor(const ParamInfo & info, WheelGuard * guard, std::function<void()> on_edit)
{
  const int64_t value = info.value.as_int();
  if (value < INT_MIN || value > INT_MAX) {
    auto * line = new QLineEdit(QString::number(value));
    QObject::connect(line, &QLineEdit::textEdited, line, [on_edit](const QString &) { on_edit(); });
    return line;
  }
  auto * spin = new QSpinBox;
  int64_t low = INT_MIN;
  int64_t high = INT_MAX;
  int step = 1;
  if (!info.descriptor.integer_range.empty()) {
    const auto & range = info.descriptor.integer_range[0];
    low = std::max<int64_t>(range.from_value, INT_MIN);
    high = std::min<int64_t>(range.to_value, INT_MAX);
    step = range.step > 0 ? static_cast<int>(std::min<uint64_t>(range.step, INT_MAX)) : 1;
  }
  spin->setRange(static_cast<int>(low), static_cast<int>(high));
  spin->setSingleStep(step);
  spin->setValue(static_cast<int>(value));
  spin->setKeyboardTracking(false);
  spin->setMaximumWidth(kSpinWidth);
  guard->guard(spin);
  QObject::connect(
    spin, QOverload<int>::of(&QSpinBox::valueChanged), spin, [on_edit](int) { on_edit(); });
  return spin;
}

QWidget * stringEditor(const ParamInfo & info, WheelGuard * guard, std::function<void()> on_edit)
{
  const std::string value = info.value.as_string();
  const auto choices = parseChoices(info.descriptor.description);
  if (choices.empty()) {
    auto * line = new QLineEdit(QString::fromStdString(value));
    QObject::connect(line, &QLineEdit::textEdited, line, [on_edit](const QString &) { on_edit(); });
    return line;
  }
  auto * combo = choiceBox(choices, value);
  guard->guard(combo);
  QObject::connect(
    combo, QOverload<int>::of(&QComboBox::activated), combo, [on_edit](int) { on_edit(); });
  return combo;
}

/// The items of an array parameter as text lines.
QStringList arrayLines(const rclcpp::Parameter & param)
{
  QStringList lines;
  switch (param.get_type()) {
    case Type::PARAMETER_BOOL_ARRAY:
      for (bool item : param.as_bool_array()) {
        lines << (item ? "true" : "false");
      }
      break;
    case Type::PARAMETER_INTEGER_ARRAY:
      for (int64_t item : param.as_integer_array()) {
        lines << QString::number(item);
      }
      break;
    case Type::PARAMETER_DOUBLE_ARRAY:
      for (double item : param.as_double_array()) {
        lines << QString::fromStdString(yamlDouble(item));
      }
      break;
    default:
      for (const auto & item : param.as_string_array()) {
        lines << QString::fromStdString(item);
      }
  }
  return lines;
}

QWidget * arrayEditor(const ParamInfo & info, std::function<void()> on_edit)
{
  const QStringList lines = arrayLines(info.value);
  auto * text = new QPlainTextEdit(lines.join('\n'));
  text->setPlaceholderText("one item per line");
  text->setTabChangesFocus(true);
  const int rows = std::clamp(static_cast<int>(lines.size()), 1, 6);
  text->setFixedHeight(text->fontMetrics().lineSpacing() * rows + 12);
  QObject::connect(text, &QPlainTextEdit::textChanged, text, [on_edit]() { on_edit(); });
  return text;
}

/// Parse every line of an array editor; false with error on the first bad item.
template <typename T, typename Parse>
bool parseLines(
  const std::vector<std::string> & lines, Parse parse, std::vector<T> & out, std::string & error)
{
  for (const auto & line : lines) {
    const auto item = parse(line);
    if (!item) {
      error = "not a valid item: '" + line + "'";
      return false;
    }
    out.push_back(static_cast<T>(*item));
  }
  return true;
}

std::optional<rclcpp::Parameter> readArray(
  QPlainTextEdit * text, const rclcpp::Parameter & original, std::string & error)
{
  const auto lines = splitLines(text->toPlainText().toStdString());
  const std::string & name = original.get_name();
  switch (original.get_type()) {
    case Type::PARAMETER_BOOL_ARRAY: {
      std::vector<bool> items;
      return parseLines(lines, parseBool, items, error)
               ? std::optional(rclcpp::Parameter(name, items))
               : std::nullopt;
    }
    case Type::PARAMETER_INTEGER_ARRAY: {
      std::vector<int64_t> items;
      return parseLines(lines, parseInteger, items, error)
               ? std::optional(rclcpp::Parameter(name, items))
               : std::nullopt;
    }
    case Type::PARAMETER_DOUBLE_ARRAY: {
      std::vector<double> items;
      return parseLines(lines, parseDouble, items, error)
               ? std::optional(rclcpp::Parameter(name, items))
               : std::nullopt;
    }
    default:
      return rclcpp::Parameter(name, lines);
  }
}
}  // namespace

QWidget * makeEditor(const ParamInfo & info, WheelGuard * guard, std::function<void()> on_edit)
{
  QWidget * editor = nullptr;
  switch (info.value.get_type()) {
    case Type::PARAMETER_BOOL: {
      auto * box = new QCheckBox;
      box->setChecked(info.value.as_bool());
      QObject::connect(box, &QCheckBox::toggled, box, [on_edit](bool) { on_edit(); });
      editor = box;
      break;
    }
    case Type::PARAMETER_INTEGER:
      editor = integerEditor(info, guard, on_edit);
      break;
    case Type::PARAMETER_DOUBLE:
      editor = doubleEditor(info, guard, on_edit);
      break;
    case Type::PARAMETER_STRING:
      editor = stringEditor(info, guard, on_edit);
      break;
    case Type::PARAMETER_BOOL_ARRAY:
    case Type::PARAMETER_INTEGER_ARRAY:
    case Type::PARAMETER_DOUBLE_ARRAY:
    case Type::PARAMETER_STRING_ARRAY:
      editor = arrayEditor(info, on_edit);
      break;
    default: {
      auto * line = new QLineEdit(QString::fromStdString(info.value.value_to_string()));
      line->setReadOnly(true);
      editor = line;
    }
  }
  editor->setToolTip(describe(info));
  editor->setEnabled(!info.descriptor.read_only);
  return editor;
}

std::optional<rclcpp::Parameter> readEditor(
  QWidget * editor, const rclcpp::Parameter & original, std::string & error)
{
  const std::string & name = original.get_name();
  if (auto * box = qobject_cast<QCheckBox *>(editor)) {
    return rclcpp::Parameter(name, box->isChecked());
  }
  if (auto * spin = qobject_cast<QSpinBox *>(editor)) {
    return rclcpp::Parameter(name, static_cast<int64_t>(spin->value()));
  }
  if (auto * spin = qobject_cast<QDoubleSpinBox *>(editor)) {
    return rclcpp::Parameter(name, spin->value());
  }
  if (auto * combo = qobject_cast<QComboBox *>(editor)) {
    return rclcpp::Parameter(name, combo->currentText().toStdString());
  }
  if (auto * text = qobject_cast<QPlainTextEdit *>(editor)) {
    return readArray(text, original, error);
  }
  if (auto * line = qobject_cast<QLineEdit *>(editor)) {
    if (line->isReadOnly()) {
      return original;
    }
    if (original.get_type() == Type::PARAMETER_INTEGER) {
      const auto value = parseInteger(line->text().toStdString());
      if (!value) {
        error = "not an integer: '" + line->text().toStdString() + "'";
        return std::nullopt;
      }
      return rclcpp::Parameter(name, *value);
    }
    return rclcpp::Parameter(name, line->text().toStdString());
  }
  return original;
}

QString describe(const ParamInfo & info)
{
  const auto & d = info.descriptor;
  QString text = QString::fromStdString(d.description);
  if (!d.floating_point_range.empty()) {
    text += QString("\nrange %1 .. %2")
              .arg(QString::fromStdString(yamlDouble(d.floating_point_range[0].from_value)))
              .arg(QString::fromStdString(yamlDouble(d.floating_point_range[0].to_value)));
  }
  if (!d.integer_range.empty()) {
    text += QString("\nrange %1 .. %2")
              .arg(d.integer_range[0].from_value)
              .arg(d.integer_range[0].to_value);
  }
  if (d.read_only) {
    text += "\nread-only: set it in the parameter file and restart the node";
  }
  return text.trimmed();
}

QComboBox * choiceBox(const std::vector<std::string> & choices, const std::string & current)
{
  auto * combo = new QComboBox;
  for (const auto & choice : choices) {
    combo->addItem(QString::fromStdString(choice));
  }
  const QString shown = QString::fromStdString(current);
  if (combo->findText(shown) < 0) {
    combo->addItem(shown);
  }
  combo->setCurrentText(shown);
  return combo;
}

}  // namespace dharma_rviz
