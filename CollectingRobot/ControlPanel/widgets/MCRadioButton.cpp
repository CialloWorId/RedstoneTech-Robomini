#include "MCRadioButton.h"

MCRadioButton::MCRadioButton(QWidget *parent): QRadioButton(parent)
{
}

void MCRadioButton::paintEvent(QPaintEvent *event)
{
    QStyleOptionButton opt;
    initStyleOption(&opt);

    QPainter painter(this);

    // 用 QSS 正常绘制背景和指示器，文字由下面手动绘制以加阴影
    QStyleOptionButton indicatorOpt = opt;
    indicatorOpt.text.clear();
    style()->drawControl(QStyle::CE_RadioButton, &indicatorOpt, &painter, this);

    // 获取 QSS 布局后的文字区域
    QRect textRect = style()->subElementRect(QStyle::SE_RadioButtonContents, &opt, this);
    Qt::Alignment alignment = QStyle::visualAlignment(opt.direction, Qt::AlignLeft | Qt::AlignVCenter);

    // 画阴影文字
    painter.setPen(QColor(63, 63, 63));
    painter.setFont(font());
    painter.drawText(textRect.adjusted(2, 2, 2, 2), alignment, text());

    // 画正常的白色文字
    painter.setPen(Qt::white);
    painter.drawText(textRect, alignment, text());
}
