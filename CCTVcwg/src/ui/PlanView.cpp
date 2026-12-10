#include "PlanView.h"
#include "../geometry/VisibilityCalculator.h"
#include "../import/GeoJsonReader.h"

#include <QApplication>
#include <QBrush>
#include <QColor>
#include <QGraphicsItem>
#include <QGraphicsScene>
#include <QHelpEvent>
#include <QLabel>
#include <QLineF>
#include <QLocale>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPen>
#include <QRectF>
#include <QScrollBar>
#include <QString>
#include <QToolTip>
#include <QVariant>
#include <QWheelEvent>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <unordered_set>
#include <utility>
#include <vector>

#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>


namespace
{
constexpr int objectIdRole = 0;
constexpr double radiansPerDegree = 0.017453292519943295;

// Переводит координаты плана в координаты сцены.
QPointF toScenePoint(const PlanPoint& point)
{
    return {point.xMeters, -point.yMeters};
}

// Переводит координаты сцены в координаты плана.
PlanPoint toPlanPoint(const QPointF& point)
{
    return {point.x(), -point.y()};
}

// Добавляет замкнутый контур к графическому пути.
void appendRing(QPainterPath& path, const std::vector<PlanPoint>& ring)
{
    if (ring.size() < 3)
        return;

    path.moveTo(toScenePoint(ring.front()));

    for (std::size_t i = 1; i < ring.size(); ++i)
        path.lineTo(toScenePoint(ring[i]));

    path.closeSubpath();
}

// Формирует основание части здания с учётом дворов.
QPainterPath footprintPath(const BuildingFootprint& part)
{
    QPainterPath path;
    path.setFillRule(Qt::OddEvenFill);
    appendRing(path, part.outerRing);

    for (const auto& hole : part.innerRings)
        appendRing(path, hole);

    return path;
}

// Проверяет пересечение диапазонов по обеим координатам.
bool overlaps(const QRectF& first, const QRectF& second)
{
    return first.left() <= second.right() && first.right() >= second.left() &&
           first.top() <= second.bottom() && first.bottom() >= second.top();
}

// Возвращает границы внешнего контура в координатах сцены.
QRectF ringBounds(const std::vector<PlanPoint>& ring)
{
    auto low = toScenePoint(ring.front());
    auto high = low;
    for (const auto& point : ring)
    {
        const auto scenePoint = toScenePoint(point);
        low.setX(std::min(low.x(), scenePoint.x()));
        low.setY(std::min(low.y(), scenePoint.y()));
        high.setX(std::max(high.x(), scenePoint.x()));
        high.setY(std::max(high.y(), scenePoint.y()));
    }
    return {low, high};
}

// Строит видимую область на плоскости заданной высоты.
QPainterPath coveragePath(const CameraPlacement& camera, const Project& project, double z)
{
    const double width = VisibilityCalculator::sliceAzimuthWidth(camera);
    const double start = std::remainder(camera.pose.azimuthDegrees, 360.0) - width / 2.0;
    const QPointF center = toScenePoint(camera.pose.position);
    const double range = camera.model.rangeMeters + 1e-6;
    const QPointF radius(range, range);
    const QRectF reach(center - radius, center + radius);
    std::vector<double> angles{0.0, width};

    for (double angle = 1.0; angle < width; angle += 1.0)
        angles.push_back(angle);

    // Добавляет направление через вершину препятствия.
    const auto addVertex = [&](PlanPoint point) {
        const auto bearing = VisibilityCalculator::bearing(camera.pose.position, point);

        if (!bearing)
            return;

        const double angle = std::fmod(*bearing - start + 720.0, 360.0);

        if (angle > 0.0 && angle < width)
            angles.push_back(angle);
    };

    std::vector<Building> nearbyBuildings;
    for (const auto& building : project.buildings())
    {
        Building nearby{building.id, {}, building.heightMeters};
        for (const auto& part : building.footprints)
        {
            if (part.outerRing.empty() || !overlaps(reach, ringBounds(part.outerRing)))
                continue;

            nearby.footprints.push_back(part);
            for (const auto& point : part.outerRing)
                addVertex(point);

            for (const auto& hole : part.innerRings)
            {
                for (const auto& point : hole)
                    addVertex(point);
            }

        }
        if (!nearby.footprints.empty())
            nearbyBuildings.push_back(std::move(nearby));
    }

    std::vector<Fence> nearbyFences;
    for (const auto& fence : project.fences())
    {
        const QRectF bounds(toScenePoint(fence.segment.start), toScenePoint(fence.segment.end));
        if (!overlaps(reach, bounds.normalized()))
            continue;

        nearbyFences.push_back(fence);
        addVertex(fence.segment.start);
        addVertex(fence.segment.end);
    }

    std::sort(angles.begin(), angles.end());

    // Возвращает точку сцены по направлению и дальности.
    const auto screenPoint = [&](double angle, double radius) {
        // Начало и конец полного оборота должны давать один и тот же луч.
        const double radians = std::fmod(angle + 720.0, 360.0) * radiansPerDegree;
        return center + QPointF(std::sin(radians) * radius, -std::cos(radians) * radius);
    };

    // Вычисляет интервалы видимости для заданного направления.
    const auto spans = [&](double angle) {
        return VisibilityCalculator::visibleRay(
            camera, angle, z, nearbyBuildings, nearbyFences);
    };

    QPainterPath path;
    path.setFillRule(Qt::WindingFill);

    // Дробит угловой интервал возле границ тени, пока соседние лучи можно соединить.
    std::size_t remainingRefinements = 32768;
    const auto drawInterval = [&](const auto& draw, double a, double b,
                                  const std::vector<VisibilityCalculator::Span>& left,
                                  const std::vector<VisibilityCalculator::Span>& right,
                                  int depth) -> void {
        const double middleAngle = (a + b) / 2.0;
        const auto middle = spans(middleAngle);
        bool consistent = left.size() == middle.size() && middle.size() == right.size();
        // Ограничивает погрешность линейной интерполяции границ примерно одним сантиметром.
        constexpr double toleranceMeters = 0.01;
        const double chordFactor = std::cos((b - a) * radiansPerDegree / 2.0);
        for (std::size_t j = 0; consistent && j < middle.size(); ++j)
        {
            consistent = std::abs(middle[j].nearMeters - (left[j].nearMeters + right[j].nearMeters) / 2.0)
                             <= toleranceMeters &&
                         std::abs(middle[j].farMeters - (left[j].farMeters + right[j].farMeters) / 2.0)
                             <= toleranceMeters &&
                         middle[j].farMeters * (1.0 - chordFactor) <= 0.001;
        }

        if (!consistent)
        {
            if (depth > 0 && remainingRefinements != 0)
            {
                --remainingRefinements;
                draw(draw, a, middleAngle, left, middle, depth - 1);
                draw(draw, middleAngle, b, middle, right, depth - 1);
            }
            return;
        }

        for (std::size_t j = 0; j < left.size(); ++j)
        {
            path.moveTo(screenPoint(a, left[j].nearMeters));
            path.lineTo(screenPoint(a, left[j].farMeters));
            path.lineTo(screenPoint(b, right[j].farMeters));
            path.lineTo(screenPoint(b, right[j].nearMeters));
            path.closeSubpath();
        }
    };

    for (std::size_t i = 1; i < angles.size(); ++i)
    {
        const double a = start + angles[i - 1];
        const double b = start + angles[i];
        if (b - a < 1e-8)
            continue;

        const double inset = (b - a) * 1e-6;
        drawInterval(drawInterval, a, b, spans(a + inset), spans(b - inset), 8);
    }

    // Интервалы лучей уже учитывают препятствия на высоте среза.
    return path;
}
}

// Настраивает графическую сцену, масштаб и подпись размеров.
PlanView::PlanView(QWidget* parent)
    : QGraphicsView(parent)
{
    setScene(new QGraphicsScene(this));
    viewport()->setMouseTracking(true);
    setSceneRect(-100000.0, -100000.0, 200000.0, 200000.0);
    setTransformationAnchor(QGraphicsView::NoAnchor);
    setCacheMode(QGraphicsView::CacheBackground);
    setBackgroundBrush(QColor(248, 249, 250));
    setRenderHint(QPainter::Antialiasing);

    dimensions_ = new QLabel(viewport());
    dimensions_->setAttribute(Qt::WA_TransparentForMouseEvents);
    dimensions_->setStyleSheet(QStringLiteral(
        "QLabel { background: #fbfcfd; color: #273444; padding: 3px 6px; "
        "border: 1px solid #d7dce2; border-radius: 4px; }"));
    dimensions_->hide();

    scale(12.0, 12.0);
    centerOn(10.0, -10.0);
}

// Подготавливает фон карты и центрирует окно по границам области.
void PlanView::showImportedMap(const ImportedMap& map)
{
    // Преобразует линейные объекты подложки в пути с границами для отрисовки.
    const auto buildLinePaths = [](const auto& lines, std::vector<MapPath>& paths) {
        paths.clear();
        paths.reserve(lines.size());
        for (const auto& line : lines)
        {
            if (line.size() < 2)
                continue;

            QPainterPath path(toScenePoint(line.front()));
            for (std::size_t i = 1; i < line.size(); ++i)
                path.lineTo(toScenePoint(line[i]));

            const QRectF bounds = path.boundingRect().adjusted(-0.001, -0.001, 0.001, 0.001);
            paths.push_back({std::move(path), bounds});
        }
    };
    buildLinePaths(map.roads, mapRoads_);
    buildLinePaths(map.waterways, mapWaterways_);

    mapWater_.clear();
    mapWater_.reserve(map.water.size());
    for (const auto& part : map.water)
    {
        auto path = footprintPath(part);
        const QRectF bounds = path.boundingRect();
        mapWater_.push_back({std::move(path), bounds});
    }

    resetCachedContent();
    const QRectF bounds = QRectF(toScenePoint(map.bounds.start),
                                 toScenePoint(map.bounds.end)).normalized();
    const double width = std::max(bounds.width(), 20.0);
    const double height = std::max(bounds.height(), 20.0);
    const double zoom = std::min(std::max(1, viewport()->width() - 48) / width,
                                 std::max(1, viewport()->height() - 48) / height);
    const double scale = std::clamp(zoom, 0.0001, 96.0);
    mapMinimumZoom_ = std::min(0.8, scale);
    setTransform(QTransform::fromScale(scale, scale));
    centerOn(bounds.center());
    viewport()->update();
}

// Рисует серую сетку с шагом, зависящим от масштаба.
void PlanView::drawBackground(QPainter* painter, const QRectF& rect)
{
    QGraphicsView::drawBackground(painter, rect);

    const double pixelsPerMeter = transform().m11();
    const double step = std::max(1.0, std::pow(10.0, std::ceil(std::log10(8.0 / pixelsPerMeter))));

    QPen minor(QColor(100, 110, 120, 23));
    QPen major(QColor(100, 110, 120, 44));
    minor.setCosmetic(true);
    major.setCosmetic(true);

    painter->save();
    painter->setRenderHint(QPainter::Antialiasing, false);

    for (auto index = static_cast<long long>(std::ceil(rect.left() / step));
         index * step <= rect.right(); ++index)
    {
        painter->setPen(index % 5 == 0 ? major : minor);
        const double x = index * step;
        painter->drawLine(QLineF(x, rect.top(), x, rect.bottom()));
    }

    for (auto index = static_cast<long long>(std::ceil(rect.top() / step));
         index * step <= rect.bottom(); ++index)
    {
        painter->setPen(index % 5 == 0 ? major : minor);
        const double y = index * step;
        painter->drawLine(QLineF(rect.left(), y, rect.right(), y));
    }

    painter->setRenderHint(QPainter::Antialiasing, true);
    painter->setPen(Qt::NoPen);
    painter->setBrush(QColor(196, 224, 239));
    const auto drawVisible = [&](const std::vector<MapPath>& paths, const QRectF& area) {
        for (const auto& entry : paths)
            if (area.intersects(entry.bounds))
                painter->drawPath(entry.path);
    };

    drawVisible(mapWater_, rect);

    QPen roads(QColor(161, 167, 176));
    roads.setCosmetic(true);
    roads.setWidthF(1.6);
    painter->setPen(roads);
    painter->setBrush(Qt::NoBrush);
    const double margin = 2.0 / pixelsPerMeter;
    const auto visibleLines = rect.adjusted(-margin, -margin, margin, margin);
    drawVisible(mapRoads_, visibleLines);
    QPen waterways(QColor(115, 170, 206));
    waterways.setCosmetic(true);
    waterways.setWidthF(1.6);
    painter->setPen(waterways);
    drawVisible(mapWaterways_, visibleLines);
    painter->restore();
}

// Сохраняет варианты обводки и способ их установки для объекта плана.
template <typename Item>
void PlanView::trackSelection(PlanObjectId id, Item* item, const QPen& highlighted)
{
    const auto normal = item->pen();
    selectionStyles_[id].push_back([item, normal, highlighted](bool selected) {
        item->setPen(selected ? highlighted : normal);
    });
}

// Обновляет обводки прежнего и нового выделения.
void PlanView::highlightSelection(PlanObjectId id)
{
    if (id == highlightedId_)
        return;

    const auto apply = [&](PlanObjectId objectId, bool selected) {
        const auto found = selectionStyles_.find(objectId);
        if (found != selectionStyles_.end())
            for (const auto& setStyle : found->second)
                setStyle(selected);
    };
    apply(highlightedId_, false);
    highlightedId_ = id;
    apply(highlightedId_, true);
}

// Отображает части здания на плане.
void PlanView::drawBuilding(const Building& building)
{
    QPen pen(QColor(64, 72, 82));
    pen.setCosmetic(true);
    auto highlighted = pen;
    highlighted.setColor(QColor(30, 100, 210));
    highlighted.setWidth(2);

    const QString tooltip = building.heightMeters
                                ? tr("Высота %1 м").arg(QLocale().toString(*building.heightMeters, 'f', 2))
                                : tr("Высота не задана");

    for (const auto& part : building.footprints)
    {
        auto* item = scene()->addPath(
            footprintPath(part), pen, QBrush(QColor(185, 194, 204)));

        item->setData(objectIdRole, QVariant::fromValue<qulonglong>(building.id));
        item->setToolTip(tooltip);
        trackSelection(building.id, item, highlighted);
    }
}

// Отображает покрытие цели и поясняет, соответствует ли её высота срезу.
void PlanView::drawObservationPoint(const ObservationPoint& point, bool covered, PlanObjectId id,
                                    std::optional<double> sliceHeight)
{
    const QPointF position = toScenePoint(point.position);
    const bool otherHeight = sliceHeight && std::abs(point.heightMeters - *sliceHeight) > 1e-6;
    const bool outsideOutline = covered && sliceHeight && !otherHeight &&
                                (!selectedCoverage_ ||
                                 (position != selectedCameraPosition_ &&
                                  !selectedCoverage_->path().contains(position)));

    QColor color = covered ? QColor(32, 147, 80) : QColor(196, 45, 50);
    if (otherHeight || outsideOutline)
        color = QColor(107, 116, 128);

    auto* marker = scene()->addEllipse(-4, -4, 8, 8, QPen(Qt::NoPen), QBrush(color));
    marker->setFlag(QGraphicsItem::ItemIgnoresTransformations);
    marker->setPos(position);
    marker->setZValue(1.0);
    marker->setData(objectIdRole, QVariant::fromValue<qulonglong>(id));

    QString tooltip = tr("Цель №%1. Высота точки: %2 м. %3")
                          .arg(static_cast<qulonglong>(id))
                          .arg(QLocale().toString(point.heightMeters, 'f', 2))
                          .arg(covered ? tr("Видна на своей высоте.") : tr("На своей высоте не видна."));
    if (otherHeight)
        tooltip += tr(" Высота среза: %1 м.").arg(QLocale().toString(*sliceHeight, 'f', 2));
    else if (outsideOutline)
        tooltip += tr(" Точка за границей нарисованного сектора.");
    marker->setToolTip(tooltip);
    trackSelection(id, marker, QPen(QColor(30, 100, 210), 2));
}

// Отображает камеру и покрытие выбранной камеры.
void PlanView::drawCamera(const CameraPlacement& camera, bool selected,
                          const Project& project, double z)
{
    if (selected)
    {
        selectedCameraPosition_ = toScenePoint(camera.pose.position);
        selectedCoverage_ = scene()->addPath(
            coveragePath(camera, project, z), QPen(Qt::NoPen),
            QBrush(QColor(38, 112, 210, 70)));

        selectedCoverage_->setZValue(0.5);
    }

    QPainterPath symbol;
    symbol.addRect(-4, -4, 8, 8);
    symbol.moveTo(0, -4);
    symbol.lineTo(0, -13);
    symbol.moveTo(-3, -10);
    symbol.lineTo(0, -13);
    symbol.lineTo(3, -10);

    const QColor color(42, 98, 180);
    auto* marker = scene()->addPath(symbol, QPen(color, 1.5), QBrush(color));
    marker->setFlag(QGraphicsItem::ItemIgnoresTransformations);
    marker->setPos(toScenePoint(camera.pose.position));
    marker->setRotation(camera.pose.azimuthDegrees);
    marker->setZValue(2.0);
    marker->setData(objectIdRole, QVariant::fromValue<qulonglong>(camera.id));
    marker->setToolTip(tr("Камера №%1. %2. Азимут %3°, наклон %4°, высота %5 м.")
                           .arg(static_cast<qulonglong>(camera.id))
                           .arg(QString::fromStdString(camera.model.name))
                           .arg(camera.pose.azimuthDegrees, 0, 'f', 1)
                           .arg(camera.pose.tiltDegrees, 0, 'f', 1)
                           .arg(camera.pose.heightMeters, 0, 'f', 1));
}

// Обновляет предварительную область обзора.
void PlanView::previewCamera(const CameraPlacement& camera, const Project& project, double z)
{
    if (!cameraPreview_)
    {
        cameraPreview_ = scene()->addPath(
            QPainterPath(), QPen(Qt::NoPen), QBrush(QColor(64, 150, 230, 90)));

        cameraPreview_->setAcceptedMouseButtons(Qt::NoButton);
        cameraPreview_->setZValue(0.75);
    }

    cameraPreview_->setPath(coveragePath(camera, project, z));
    cameraPreview_->show();
}

// Отображает отрезок ограждения и его высоту.
void PlanView::drawFence(const Fence& fence)
{
    QPen pen(QColor(129, 84, 40));
    pen.setWidth(0);
    pen.setCosmetic(true);

    auto* item = scene()->addLine(
        QLineF(toScenePoint(fence.segment.start), toScenePoint(fence.segment.end)), pen);

    item->setZValue(0.8);
    item->setData(objectIdRole, QVariant::fromValue<qulonglong>(fence.id));
    item->setToolTip(tr("Высота %1 м").arg(QLocale().toString(fence.heightMeters, 'f', 2)));
}

// Перебирает уникальные объекты возле точки, начиная с верхнего.
PlanObjectId PlanView::objectAt(PlanPoint point, PlanObjectId after) const
{
    const QPoint at = mapFromScene(toScenePoint(point));
    const QRect area(at - QPoint(3, 3), QSize(7, 7));
    std::unordered_set<PlanObjectId> visited;
    PlanObjectId first = 0;
    bool selectNext = false;
    for (const auto* item : items(area))
    {
        const auto id = item->data(objectIdRole).toULongLong();
        if (id == 0 || !visited.insert(id).second)
            continue;
        if (first == 0)
            first = id;
        if (selectNext || after == 0)
            return id;
        selectNext = id == after;
    }
    return first;
}

// Показывает размеры рядом с текущей точкой построения.
void PlanView::showDimensions(const QString& text, PlanPoint position)
{
    QToolTip::hideText();
    dimensions_->setText(text);
    dimensions_->adjustSize();

    const QPoint point = mapFromScene(toScenePoint(position));
    const int maxX = std::max(0, viewport()->width() - dimensions_->width());
    const int maxY = std::max(0, viewport()->height() - dimensions_->height());

    dimensions_->move(std::clamp(point.x() + 14, 0, maxX),
                      std::clamp(point.y() + 18, 0, maxY));
    dimensions_->show();
}

// Показывает предварительный прямоугольник и его размеры.
void PlanView::showBuildingPreview(const PlanPoint& first, const PlanPoint& second)
{
    if (!buildingPreview_)
    {
        QPen pen(QColor(35, 105, 210));
        pen.setCosmetic(true);

        buildingPreview_ = scene()->addRect(
            QRectF(), pen, QBrush(QColor(35, 105, 210, 55)));

        buildingPreview_->setAcceptedMouseButtons(Qt::NoButton);
        buildingPreview_->setZValue(2.0);
    }

    const QRectF bounds = QRectF(toScenePoint(first), toScenePoint(second)).normalized();
    buildingPreview_->setRect(bounds);
    buildingPreview_->show();

    showDimensions(tr("%1 × %2 м")
                       .arg(QLocale().toString(bounds.width(), 'f', 2))
                       .arg(QLocale().toString(bounds.height(), 'f', 2)),
                   second);
}

// Показывает строящееся ограждение и отмечает конфликт красным.
void PlanView::showFencePreview(const PlanSegment& segment, bool allowed)
{
    const QLineF line(toScenePoint(segment.start), toScenePoint(segment.end));
    QPen pen(allowed ? QColor(129, 84, 40) : QColor(196, 45, 50));
    pen.setStyle(Qt::DashLine);
    pen.setCosmetic(true);
    pen.setWidth(2);

    if (!fencePreview_)
    {
        fencePreview_ = scene()->addLine(line, pen);
        fencePreview_->setZValue(2.5);
        fencePreview_->setAcceptedMouseButtons(Qt::NoButton);
    }

    fencePreview_->setLine(line);
    fencePreview_->setPen(pen);
    fencePreview_->show();

    showDimensions(tr("Длина %1 м").arg(QLocale().toString(line.length(), 'f', 2)),
                   segment.end);
}

// Скрывает элементы предварительного построения.
void PlanView::hidePreview()
{
    QToolTip::hideText();
    dimensions_->hide();

    if (roadPreview_)
        roadPreview_->hide();
    if (fencePreview_)
        fencePreview_->hide();

    if (buildingPreview_)
        buildingPreview_->hide();

    if (cameraPreview_)
        cameraPreview_->hide();
}

// Очищает сцену и сбрасывает указатели предпросмотра.
void PlanView::clearPlan()
{
    hidePreview();
    roadPreview_ = nullptr;
    fencePreview_ = nullptr;
    cameraPreview_ = nullptr;
    selectedCoverage_ = nullptr;
    buildingPreview_ = nullptr;
    selectionStyles_.clear();
    highlightedId_ = 0;
    scene()->clear();
}

// Сохраняет точку под курсором при изменении масштаба.
void PlanView::wheelEvent(QWheelEvent* event)
{
    const int delta = event->angleDelta().y();

    if (delta == 0)
    {
        event->ignore();
        return;
    }

    const QPoint position = event->position().toPoint();
    const QPointF anchor = mapToScene(position);
    const double current = transform().m11();
    const double next = std::clamp(current * std::pow(1.15, delta / 120.0), mapMinimumZoom_, 96.0);

    const double factor = next / current;
    scale(factor, factor);

    const QPoint offset = mapFromScene(anchor) - position;
    horizontalScrollBar()->setValue(horizontalScrollBar()->value() + offset.x());
    verticalScrollBar()->setValue(verticalScrollBar()->value() + offset.y());

    QToolTip::hideText();
    emit cursorMoved(toPlanPoint(mapToScene(position)));
    event->accept();
}

// Показывает высоту здания или ограждения возле курсора.
bool PlanView::viewportEvent(QEvent* event)
{
    if (event->type() != QEvent::ToolTip)
        return QGraphicsView::viewportEvent(event);

    auto* help = static_cast<QHelpEvent*>(event);

    if (dimensions_ && !dimensions_->isVisible() && !panning_)
    {
        const QRect area(help->pos() - QPoint(3, 3), QSize(7, 7));

        for (const auto* item : items(area))
        {
            if (!item->toolTip().isEmpty())
            {
                QToolTip::showText(help->globalPos(), item->toolTip(), viewport(), area);
                return true;
            }
        }
    }

    QToolTip::hideText();
    event->ignore();
    return true;
}

// Начинает перемещение плана или передаёт точку построения.
void PlanView::mousePressEvent(QMouseEvent* event)
{
    const QPoint position = event->position().toPoint();

    if (event->button() == Qt::MiddleButton)
    {
        panning_ = true;
        leftPressed_ = false;
        panPosition_ = position;
        viewport()->setCursor(Qt::ClosedHandCursor);
        QToolTip::hideText();
        event->accept();
        return;
    }

    if (event->button() != Qt::LeftButton)
    {
        QGraphicsView::mousePressEvent(event);
        return;
    }

    if (!panning_)
    {
        leftPressed_ = true;
        pressPosition_ = position;
        emit pointSelected(toPlanPoint(mapToScene(position)));
    }

    event->accept();
}

// Перемещает план и передаёт координаты курсора.
void PlanView::mouseMoveEvent(QMouseEvent* event)
{
    const QPoint point = event->position().toPoint();

    if (panning_)
    {
        const QPoint delta = point - panPosition_;
        panPosition_ = point;
        horizontalScrollBar()->setValue(horizontalScrollBar()->value() - delta.x());
        verticalScrollBar()->setValue(verticalScrollBar()->value() - delta.y());

        event->accept();
        return;
    }

    emit cursorMoved(toPlanPoint(mapToScene(point)));
    QGraphicsView::mouseMoveEvent(event);
}

// Завершает перемещение плана или установку камеры перетаскиванием.
void PlanView::mouseReleaseEvent(QMouseEvent* event)
{
    if (event->button() == Qt::MiddleButton && panning_)
    {
        panning_ = false;
        viewport()->unsetCursor();
        emit cursorMoved(toPlanPoint(mapToScene(event->position().toPoint())));
        event->accept();
        return;
    }

    if (event->button() != Qt::LeftButton)
    {
        QGraphicsView::mouseReleaseEvent(event);
        return;
    }

    const QPoint point = event->position().toPoint();
    const bool dragged = leftPressed_ && !panning_ &&
                         (point - pressPosition_).manhattanLength() >= QApplication::startDragDistance();

    leftPressed_ = false;

    if (dragged)
        emit dragFinished(toPlanPoint(mapToScene(point)));

    event->accept();
}

// Отображает линию наблюдения либо красный запрет на фасаде.
void PlanView::drawSegment(const PlanSegment& segment, PlanObjectId id,
                           bool forbidden)
{
    QPen pen(forbidden ? QColor(195, 55, 65) : QColor(35, 110, 165));
    pen.setWidth(2);
    pen.setCosmetic(true);
    if (forbidden)
        pen.setStyle(Qt::DashLine);

    auto* item = scene()->addLine(
        QLineF(toScenePoint(segment.start), toScenePoint(segment.end)), pen);
    item->setZValue(1.3);
    item->setData(objectIdRole, QVariant::fromValue<qulonglong>(id));
    pen.setWidth(4);
    trackSelection(id, item, pen);
}

// Помечает опору на плане и показывает высоту крепления.
void PlanView::drawPole(const MountPole& pole)
{
    const QColor color(121, 73, 153);
    auto* item = scene()->addRect(-5, -5, 10, 10, QPen(color, 2), QBrush(Qt::white));
    item->setFlag(QGraphicsItem::ItemIgnoresTransformations);
    item->setPos(toScenePoint(pole.position));
    item->setZValue(1.5);
    item->setData(objectIdRole, QVariant::fromValue<qulonglong>(pole.id));
    item->setToolTip(tr("Высота крепления %1 м").arg(pole.heightMeters));
    trackSelection(pole.id, item, QPen(QColor(30, 100, 210), 2));
}

// Переводит допуск в восемь экранных пикселей в метры плана.
double PlanView::facadePickTolerance() const
{
    return 8.0 / transform().m11();
}


// Отображает полосу дороги в реальном масштабе.
void PlanView::drawRoad(const Road& road)
{
    const auto part = Project::roadFootprint(road);
    if (!part)
        return;

    QPen outline(QColor(103, 112, 122));
    outline.setCosmetic(true);
    auto* item = scene()->addPath(footprintPath(*part), outline,
                                  QBrush(QColor(189, 195, 201)));
    item->setZValue(-1.0);
    item->setData(objectIdRole, QVariant::fromValue<qulonglong>(road.id));
    item->setToolTip(tr("Ширина %1 м").arg(road.widthMeters));
    outline.setColor(QColor(30, 100, 210));
    outline.setWidth(2);
    trackSelection(road.id, item, outline);
}

// Показывает полосу и отмечает конфликт красным цветом.
void PlanView::previewRoad(const Road& road, bool allowed)
{
    const auto part = Project::roadFootprint(road);
    if (!part)
    {
        if (roadPreview_)
            roadPreview_->hide();
        return;
    }

    if (!roadPreview_)
    {
        roadPreview_ = scene()->addPath(QPainterPath());
        roadPreview_->setAcceptedMouseButtons(Qt::NoButton);
        roadPreview_->setZValue(2.5);
    }

    const QColor color = allowed ? QColor(72, 114, 154, 110) : QColor(195, 55, 65, 120);
    roadPreview_->setPen(QPen(Qt::NoPen));
    roadPreview_->setBrush(QBrush(color));
    roadPreview_->setPath(footprintPath(*part));
    roadPreview_->show();
    const auto a = toScenePoint(road.centerline.front());
    const auto b = toScenePoint(road.centerline.back());
    showDimensions(tr("%1 м × %2 м").arg(QLineF(a, b).length(), 0, 'f', 2)
                       .arg(road.widthMeters, 0, 'f', 2),
                   road.centerline.back());
}

// Переносит камеры и рассчитанные зоны из локальной системы на веб-карту.
QByteArray PlanView::satelliteMapHtml(const Project& project, double heightMeters) const
{
    const auto& reference = project.mapReference();
    if (!reference)
        return {};

    constexpr double degreesToRadians = 0.017453292519943295;
    constexpr double semiMajor = 6378137.0;
    constexpr double eccentricitySquared = 0.0066943799901413165;

    const double latitude = reference->originLatitudeDegrees;
    const double longitude = reference->originLongitudeDegrees;
    const double radians = latitude * degreesToRadians;
    const double sine = std::sin(radians);
    const double denominator = std::sqrt(1.0 - eccentricitySquared * sine * sine);
    const double metersPerLongitude = semiMajor * std::cos(radians)
                                      * degreesToRadians / denominator;
    const double metersPerLatitude = semiMajor * (1.0 - eccentricitySquared)
                                     * degreesToRadians / (denominator * denominator * denominator);

    if (metersPerLongitude < 1e-6)
        return {};

    // Пересчитывает координаты сцены в пару «широта, долгота».
    const auto toLatLng = [&](const QPointF& point) {
        return QJsonArray{
            latitude - point.y() / metersPerLatitude,
            longitude + point.x() / metersPerLongitude
        };
    };

    QJsonArray cameras;
    for (const auto& camera : project.cameras())
    {
        QJsonArray rings;
        const auto area = coveragePath(camera, project, heightMeters);
        for (const auto& polygon : area.toSubpathPolygons())
        {
            if (polygon.size() < 3)
                continue;

            QJsonArray ring;
            for (const auto& point : polygon)
                ring.append(toLatLng(point));

            rings.append(QJsonValue(ring));
        }

        cameras.append(QJsonObject{
            {QStringLiteral("id"), QString::number(static_cast<qulonglong>(camera.id))},
            {QStringLiteral("position"), toLatLng(toScenePoint(camera.pose.position))},
            {QStringLiteral("height"), camera.pose.heightMeters},
            {QStringLiteral("azimuth"), camera.pose.azimuthDegrees},
            {QStringLiteral("rings"), rings}
        });
    }

    const QJsonObject data{
        {QStringLiteral("center"), QJsonArray{latitude, longitude}},
        {QStringLiteral("slice"), heightMeters},
        {QStringLiteral("cameras"), cameras}
    };

    QByteArray html = R"HTML(<!doctype html>
<html lang="ru">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Камеры на спутниковой карте</title>
<link rel="stylesheet" href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css"
      integrity="sha256-p4NxAoJBhIIN+hmNHrzRCf9tD/miZyoHS5obTRR9BMY=" crossorigin="">
<style>
html, body { height: 100%; margin: 0; }
body { display: flex; flex-direction: column; font: 15px system-ui, sans-serif; }
header { padding: 10px 14px; }
#map { flex: 1; }
</style>
</head>
<body>
<header id="summary"></header>
<div id="map"></div>
<script id="project-data" type="application/json">)HTML";

    html += QJsonDocument(data).toJson(QJsonDocument::Compact);

    html += R"HTML(</script>
<script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"
        integrity="sha256-20nQCchB9co0qIjJZRGuk2/Z9VM+kNiyxNV1lvTlZBo=" crossorigin=""></script>
<script>
const summary = document.getElementById('summary');

if (typeof L === 'undefined') {
    summary.textContent = 'Не удалось загрузить карту. Проверьте подключение к интернету.';
} else {
    const data = JSON.parse(document.getElementById('project-data').textContent);
    summary.textContent = 'Камер: ' + data.cameras.length
        + ' · Высота среза: ' + data.slice + ' м';

    const map = L.map('map', { preferCanvas: true }).setView(data.center, 17);
    L.tileLayer('https://services.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}', {
        maxNativeZoom: 19,
        maxZoom: 21,
        attribution: 'Esri, Vantor, Earthstar Geographics и сообщество GIS'
    }).addTo(map);

    const zones = L.featureGroup().addTo(map);
    const cameras = L.featureGroup().addTo(map);

    for (const camera of data.cameras) {
        const label = 'Камера №' + camera.id + ' · Высота: ' + camera.height
            + ' м · Азимут: ' + camera.azimuth + '°';

        if (camera.rings.length) {
            L.polygon(camera.rings, {
                color: '#38bdf8',
                stroke: false,
                fillOpacity: 0.28,
                fillRule: 'nonzero'
            }).addTo(zones);
        }

        L.circleMarker(camera.position, {
            radius: 6,
            color: '#fff',
            weight: 2,
            fillColor: '#075985',
            fillOpacity: 1
        }).bindTooltip(label).addTo(cameras);
    }

    L.control.layers({}, { 'Камеры': cameras, 'Зоны обзора': zones }, {
        collapsed: false
    }).addTo(map);

    const bounds = cameras.getBounds();
    if (zones.getBounds().isValid())
        bounds.extend(zones.getBounds());
    if (bounds.isValid())
        map.fitBounds(bounds, { padding: [28, 28], maxZoom: 19 });
}
</script>
</body>
</html>)HTML";

    return html;
}