#include "mainwindow.h"

#include "PlanView.h"
#include "ui_mainwindow.h"
#include "../geometry/VisibilityCalculator.h"
#include "../import/GeoJsonReader.h"
#include "../optimization/CameraOptimizer.h"

#include <QAction>
#include <QActionGroup>
#include <QComboBox>
#include <QDockWidget>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QMenu>
#include <QMenuBar>
#include <QKeySequence>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QShortcut>
#include <QSignalBlocker>
#include <QStatusBar>
#include <QString>
#include <QStringList>
#include <QThread>
#include <QToolBar>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <exception>
#include <memory>
#include <map>
#include <utility>
#include <variant>
#include <QDesktopServices>
#include <QSaveFile>
#include <QTemporaryDir>
#include <QUrl>

// Размещает план и подключает команды редактора.
MainWindow::MainWindow(QWidget* parent)
    : QMainWindow(parent),
    ui(new Ui::MainWindow),
    planView_(new PlanView(this))
{
    ui->setupUi(this);
    setWindowTitle(tr("Редактор плана объекта"));

    auto* layout = new QVBoxLayout(centralWidget());
    layout->setContentsMargins(0, 0, 0, 0);
    layout->addWidget(planView_);

    connect(planView_, &PlanView::pointSelected,
            this, &MainWindow::handlePlanClick);
    connect(planView_, &PlanView::cursorMoved,
            this, &MainWindow::updateDrawingPreview);

    // Завершает установку камеры при отпускании кнопки мыши.
    connect(planView_, &PlanView::dragFinished, this, [this](PlanPoint point) {
        if (drawingTool_ == DrawingTool::Camera && cameraOrigin_)
            placeCamera(point);
        else if (drawingTool_ == DrawingTool::FacadeBan && banStart_)
            addBanAt(point);
        else if (drawingTool_ == DrawingTool::Road && roadStart_)
            addRoadPoint(point);
    });

    setupHeights();
    setupDrawingTools();

    auto* fileMenu = menuBar()->addMenu(tr("Файл"));
    auto* importAction = fileMenu->addAction(tr("Импорт GeoJSON…"));
    connect(importAction, &QAction::triggered, this, &MainWindow::importGeoJson);

    auto* satelliteAction = fileMenu->addAction(tr("Открыть спутниковую карту"));
    connect(satelliteAction, &QAction::triggered, this, [this] {
        if (!project_.mapReference())
        {
            statusBar()->showMessage(tr("Сначала импортируйте участок из GeoJSON."));
            return;
        }

        static QTemporaryDir previewDirectory;
        const auto html = planView_->satelliteMapHtml(project_, sliceZ_->value());

        if (html.isEmpty() || !previewDirectory.isValid())
        {
            statusBar()->showMessage(tr("Не удалось сформировать спутниковую карту."));
            return;
        }

        const auto path = previewDirectory.filePath(QStringLiteral("satellite.html"));
        QSaveFile file(path);

        if (!file.open(QIODevice::WriteOnly) ||
            file.write(html) != html.size() || !file.commit())
        {
            statusBar()->showMessage(tr("Не удалось записать спутниковую карту."));
            return;
        }

        if (!QDesktopServices::openUrl(QUrl::fromLocalFile(path)))
            statusBar()->showMessage(tr("Не удалось открыть спутниковую карту в браузере."));
    });

    mapAttribution_ = new QLabel(tr("© OpenStreetMap contributors"), this);
    statusBar()->addPermanentWidget(mapAttribution_);
    mapAttribution_->hide();

    auto* remove = new QShortcut(QKeySequence(Qt::Key_Delete), planView_);
    remove->setContext(Qt::WidgetWithChildrenShortcut);
    remove->setAutoRepeat(false);
    connect(remove, &QShortcut::activated, this, &MainWindow::deleteSelected);

    auto* cancel = new QShortcut(QKeySequence(Qt::Key_Escape), this);
    connect(cancel, &QShortcut::activated, this, &MainWindow::cancelDrawing);

    auto* undo = new QShortcut(QKeySequence(QKeySequence::Undo), this);
    undo->setAutoRepeat(false);
    connect(undo, &QShortcut::activated, this, &MainWindow::undoLastAction);
}

// Освобождает объект формы.
    MainWindow::~MainWindow()
{
    if (optimizationThread_)
    {
        optimizationCancelled_.store(true, std::memory_order_relaxed);
        optimizationThread_->wait();
    }
    delete ui;
}

// Создаёт инструменты построения и список камер.
void MainWindow::setupDrawingTools()
{
    auto* toolbar = addToolBar(tr("Инструменты плана"));
    auto* group = new QActionGroup(toolbar);

    // Добавляет кнопку инструмента на панель.
    const auto addTool = [&](const QString& title, DrawingTool tool) {
        auto* action = toolbar->addAction(title);
        action->setCheckable(true);
        group->addAction(action);

        connect(action, &QAction::toggled, this, [this, tool](bool checked) {
            if (checked)
                selectDrawingTool(tool);
        });

        return action;
    };

    auto* select = addTool(tr("Выбор"), DrawingTool::Select);
    addTool(tr("Точка наблюдения"), DrawingTool::ObservationPoint);
    addTool(tr("Здание"), DrawingTool::Building);
    addTool(tr("Забор"), DrawingTool::Fence);
    addTool(tr("Линия наблюдения"), DrawingTool::ObservationLine);
    addTool(tr("Опора"), DrawingTool::Pole);
    addTool(tr("Запрет монтажа"), DrawingTool::FacadeBan);
    addTool(tr("Дорога"), DrawingTool::Road);
    addTool(tr("Камера"), DrawingTool::Camera);

    toolbar->addSeparator();
    cameraList_ = new QComboBox(toolbar);
    cameraList_->setToolTip(tr("Выберите камеру, чтобы увидеть сектор обзора"));
    cameraList_->addItem(tr("Все камеры"));
    toolbar->addWidget(cameraList_);

    connect(cameraList_, &QComboBox::currentIndexChanged,
            this, &MainWindow::redrawPlan);

    auto* sliceLabel = new QLabel(tr("Срез обзора"), toolbar);
    sliceZ_ = new QDoubleSpinBox(toolbar);
    sliceZ_->setRange(0.0, 1000.0);
    sliceZ_->setValue(1.5);
    sliceZ_->setSuffix(tr(" м"));
    sliceZ_->setKeyboardTracking(false);
    sliceZ_->setToolTip(tr("Высота синего сектора. Точки на другой высоте показаны серым."));
    sliceLabel->setBuddy(sliceZ_);
    toolbar->addWidget(sliceLabel);
    toolbar->addWidget(sliceZ_);
    connect(sliceZ_, &QDoubleSpinBox::valueChanged, this, [this] {
        sliceHeightEdited_ = true;
        redrawPlan();
    });

    toolbar->addSeparator();
    optimizeAction_ = toolbar->addAction(tr("Подобрать камеры"));
    connect(optimizeAction_, &QAction::triggered, this, &MainWindow::toggleOptimization);

    select->setChecked(true);
}

// Загружает новую карту только после проверки файла и подтверждения замены.
void MainWindow::importGeoJson()
{
    const QString path = QFileDialog::getOpenFileName(
        this, tr("Импорт GeoJSON"), {}, tr("GeoJSON (*.geojson *.json)"));
    if (path.isEmpty())
        return;

    QString error;
    auto imported = GeoJsonReader::read(path, error);
    if (!imported)
    {
        QMessageBox::warning(this, tr("Импорт GeoJSON"), error);
        return;
    }

    if (project_.mapReference() || !project_.buildings().empty() || !project_.targets().empty() ||
        !project_.cameras().empty() || !project_.fences().empty() || !project_.poles().empty() ||
        !project_.roads().empty())
    {
        const auto answer = QMessageBox::question(this, tr("Импорт GeoJSON"),
                                                  tr("Импорт заменит текущий план. Продолжить?"), QMessageBox::Yes | QMessageBox::Cancel,
                                                  QMessageBox::Cancel);
        if (answer != QMessageBox::Yes)
            return;
    }

    invalidateOptimization();
    project_ = std::move(imported->project);
    sliceHeightEdited_ = false;
    {
        const QSignalBlocker blocker(sliceZ_);
        sliceZ_->setValue(1.5);
    }
    syncCameraList(0);
    selectDrawingTool(drawingTool_);
    planView_->showImportedMap(*imported);
    mapAttribution_->show();
    statusBar()->showMessage(tr("Зданий: %1. Зданий с высотой по умолчанию: %2. Линий дорог: %3. "
                                "Водных контуров: %4. Водных линий: %5. Пропущено объектов: %6.")
                                 .arg(static_cast<qulonglong>(project_.buildings().size()))
                                 .arg(static_cast<qulonglong>(imported->unknownBuildingHeights))
                                 .arg(static_cast<qulonglong>(imported->roads.size()))
                                 .arg(static_cast<qulonglong>(imported->water.size()))
                                 .arg(static_cast<qulonglong>(imported->waterways.size()))
                                 .arg(static_cast<qulonglong>(imported->skippedObjects)));
}

// Запускает расчёт по копии плана, сохраняя доступ к интерфейсу.
void MainWindow::toggleOptimization()
{
    if (optimizationThread_)
    {
        optimizationCancelled_.store(true, std::memory_order_relaxed);
        optimizeAction_->setEnabled(false);
        statusBar()->showMessage(tr("Отмена подбора камер…"));
        return;
    }

    if (project_.targets().empty())
    {
        statusBar()->showMessage(tr("Добавьте точку или линию наблюдения перед подбором."));
        return;
    }

    optimizationCancelled_.store(false, std::memory_order_relaxed);

    auto result = std::make_shared<OptimizationResult>();
    auto* worker = QThread::create([snapshot = project_, result, flag = &optimizationCancelled_]() {
        try
        {
            // Учебный набор используется до подключения каталога.
            const std::vector<CameraModel> models{
                {1, "Обзорная", 350000, 30.0, 100.0, 60.0},
                {2, "Универсальная", 600000, 60.0, 75.0, 45.0},
                {3, "Дальняя", 950000, 120.0, 45.0, 30.0}
            };
            const auto candidates = CandidateGenerator::generate(snapshot, models, {}, flag);
            *result = CameraOptimizer::solve(candidates, {}, flag);
        }
        catch (const std::exception&)
        {
            // Ошибка расчёта отображается в главном потоке.
            result->status = OptimizationStatus::NotRun;
        }
    });
    worker->setParent(this);
    optimizationThread_ = worker;
    connect(worker, &QThread::finished, this, [this, worker, result]() {
        optimizationThread_ = nullptr;
        worker->deleteLater();
        optimizeAction_->setText(tr("Подобрать камеры"));
        optimizeAction_->setEnabled(true);
        if (optimizationCancelled_.load(std::memory_order_relaxed))
            result->status = OptimizationStatus::Cancelled;
        showOptimizationResult(std::move(*result));
    }, Qt::QueuedConnection);

    optimizeAction_->setText(tr("Отменить подбор"));
    statusBar()->showMessage(tr("Выполняется подбор камер…"));
    worker->start();
}

// Выводит итог поиска, устанавливает найденные камеры и перечисляет непокрытые цели.
void MainWindow::showOptimizationResult(OptimizationResult result)
{
    switch (result.status)
    {
    case OptimizationStatus::Optimal:
    case OptimizationStatus::Feasible:
    case OptimizationStatus::Infeasible:
    {
        const auto installed = result.placements.size();
        if (!project_.replaceAutomaticCameras(std::move(result.placements)))
        {
            statusBar()->showMessage(tr("Не удалось установить подобранный комплект."));
            return;
        }

        selectedId_ = 0;
        syncCameraList(0);
        updateInspector();
        redrawPlan();

        const auto price = result.totalPriceKopecks;
        const QString amount = tr("%1,%2 ₽")
                                   .arg(static_cast<qulonglong>(price / 100))
                                   .arg(static_cast<qulonglong>(price % 100), 2, 10, QLatin1Char('0'));
        QString message = tr("Камер автоподбора: %1. Стоимость комплекта: %2.")
                              .arg(static_cast<qulonglong>(installed))
                              .arg(amount);
        if (result.status != OptimizationStatus::Infeasible)
            message += result.status == OptimizationStatus::Optimal
                           ? tr(" Минимум числа камер и цены при этом числе доказан среди проверенных вариантов.")
                           : tr(" Найден рабочий комплект. Минимум числа камер и цены не подтверждён.");

        if (std::any_of(project_.targets().begin(), project_.targets().end(), [](const auto& target) {
                return std::holds_alternative<ObservationLine>(target.geometry);
            }))
            message += tr(" Линии проверены по контрольным точкам.");

        if (result.uncoveredSamples.empty())
        {
            statusBar()->showMessage(message);
            break;
        }

        std::map<PlanObjectId, std::size_t> missingByTarget;
        for (const auto& sample : result.uncoveredSamples)
            ++missingByTarget[sample.targetId];

        message += tr(" Целей без полного покрытия: %1.")
                       .arg(static_cast<qulonglong>(missingByTarget.size()));
        statusBar()->showMessage(message);

        QStringList details;
        for (const auto& target : project_.targets())
        {
            const auto found = missingByTarget.find(target.id);
            if (found == missingByTarget.end())
                continue;

            const bool isLine = std::holds_alternative<ObservationLine>(target.geometry);
            const auto id = static_cast<qulonglong>(target.id);
            details.append(isLine
                               ? tr("Линия №%1. Непокрытых контрольных точек: %2.")
                                     .arg(id).arg(static_cast<qulonglong>(found->second))
                               : tr("Точка №%1.").arg(id));
        }

        QMessageBox notice(QMessageBox::Information, tr("Результат подбора"), message,
                           QMessageBox::Ok, this);
        notice.setTextFormat(Qt::PlainText);
        if (details.size() <= 8)
            notice.setInformativeText(details.join(QLatin1Char('\n')));
        else
            notice.setDetailedText(details.join(QLatin1Char('\n')));
        notice.exec();
        break;
    }

    case OptimizationStatus::SampleLimitReached:
        statusBar()->showMessage(tr("Больше %1 непокрытых контрольных точек. Разбейте план на участки.")
                                     .arg(static_cast<qulonglong>(CandidateOptions{}.maxSamples)));
        break;
    case OptimizationStatus::TimedOut:
        statusBar()->showMessage(tr("Достигнут лимит расчёта. Подбор комплекта не завершён."));
        break;
    case OptimizationStatus::Cancelled:
        statusBar()->showMessage(tr("Подбор камер отменён."));
        break;
    case OptimizationStatus::CostOverflow:
        statusBar()->showMessage(tr("Стоимость комплекта превышает допустимый диапазон."));
        break;
    case OptimizationStatus::NotRun:
        statusBar()->showMessage(tr("Не удалось выполнить подбор. Проверьте параметры плана."));
        break;
    }
}

// Отбрасывает предложения и останавливает расчёт по устаревшей копии плана.
void MainWindow::invalidateOptimization()
{
    if (optimizationThread_)
        optimizationCancelled_.store(true, std::memory_order_relaxed);
}

// Создаёт инспектор параметров инструмента или выбранного объекта.
void MainWindow::setupHeights()
{
    auto* dock = new QDockWidget(tr("Свойства"), this);
    dock->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);

    auto* panel = new QWidget(dock);
    auto* layout = new QVBoxLayout(panel);
    layout->setContentsMargins(14, 14, 14, 14);

    propertiesTitle_ = new QLabel(panel);
    auto titleFont = propertiesTitle_->font();
    titleFont.setBold(true);
    propertiesTitle_->setFont(titleFont);
    layout->addWidget(propertiesTitle_);

    properties_ = new QFormLayout;
    layout->addLayout(properties_);

    // Добавляет числовое поле с единицей измерения.
    const auto field = [&](const QString& label, double low, double high,
                           double value, const QString& unit, int decimals = 2) {
        auto* input = new QDoubleSpinBox(panel);
        input->setDecimals(decimals);
        input->setRange(low, high);
        input->setValue(value);
        input->setSuffix(unit);
        input->setKeyboardTracking(false);
        properties_->addRow(label, input);
        return input;
    };

    const QString meters = tr(" м");
    cameraZ_ = field(tr("Высота"), 0.0, 1000.0, 4.0, meters);
    tilt_ = field(tr("Наклон вниз"), -90.0, 90.0, 12.0, tr("°"));
    vfov_ = field(tr("Вертикальный угол"), 0.1, 180.0, 60.0, tr("°"));
    targetZ_ = field(tr("Высота"), 0.0, 1000.0, 1.5, meters);
    buildingZ_ = field(tr("Высота"), 0.01, 1000.0, 8.0, meters);
    fenceZ_ = field(tr("Высота"), 0.01, 1000.0, 2.0, meters);
    editWidth_ = field(tr("Ширина"), 0.001, 200000.0, 1.0, meters, 3);
    editLength_ = field(tr("Длина"), 0.001, 200000.0, 1.0, meters, 3);
    editHeight_ = field(tr("Высота"), 0.0, 1000.0, 0.0, meters, 3);

    lineStep_ = field(tr("Шаг точек"), 0.1, 1000, 2, meters);
    lineHeight_ = field(tr("Высота"), 0, 1000, 1.5, meters);
    poleHeight_ = field(tr("Высота крепления"), 0.01, 1000, 3, meters);
    roadWidth_ = field(tr("Ширина дороги"), 0.1, 1000.0, 4.0, meters);

    propertiesMessage_ = new QLabel(panel);
    propertiesMessage_->setWordWrap(true);
    layout->addWidget(propertiesMessage_);

    apply_ = new QPushButton(tr("Применить"), panel);
    layout->addWidget(apply_);
    deleteButton_ = new QPushButton(tr("Удалить"), panel);
    layout->addWidget(deleteButton_);
    connect(deleteButton_, &QPushButton::clicked, this, &MainWindow::deleteSelected);
    layout->addStretch();

    connect(apply_, &QPushButton::clicked, this, &MainWindow::applyProperties);
    connect(editWidth_, &QDoubleSpinBox::valueChanged, this, &MainWindow::previewResize);
    connect(editLength_, &QDoubleSpinBox::valueChanged, this, &MainWindow::previewResize);

    dock->setWidget(panel);
    addDockWidget(Qt::RightDockWidgetArea, dock);
}

// Переключает инструмент и завершает текущее взаимодействие.
void MainWindow::selectDrawingTool(DrawingTool tool)
{
    drawingTool_ = tool;
    selectedId_ = 0;
    cameraOrigin_.reset();
    banStart_.reset();
    roadStart_.reset();
    firstBuildingCorner_.reset();
    fenceStart_.reset();
    lineStart_.reset();

    updateInspector();
    redrawPlan();

    switch (tool)
    {
    case DrawingTool::ObservationLine:
        statusBar()->showMessage(tr("Укажите начало линии наблюдения."));
        break;
    case DrawingTool::Pole:
        statusBar()->showMessage(tr("Укажите место монтажной опоры."));
        break;
    case DrawingTool::Road:
        statusBar()->showMessage(tr("Укажите начало осевой линии дороги."));
        break;
    case DrawingTool::FacadeBan:
        statusBar()->showMessage(tr("Начните запрет на фасаде и протяните его вдоль стены."));
        break;
    case DrawingTool::Select:
        statusBar()->showMessage(tr("Щёлкните по объекту на плане. Повторный щелчок перебирает объекты под курсором."));
        break;

    case DrawingTool::ObservationPoint:
        statusBar()->showMessage(tr("Укажите положение цели."));
        break;

    case DrawingTool::Building:
        statusBar()->showMessage(tr("Укажите первый угол здания."));
        break;

    case DrawingTool::Fence:
        statusBar()->showMessage(tr("Укажите начало ограждения."));
        break;

    case DrawingTool::Camera:
        statusBar()->showMessage(
            tr("Зажмите левую кнопку и выберите направление."));
        break;
    }
}

// Передаёт точку активному инструменту.
void MainWindow::handlePlanClick(PlanPoint position)
{
    switch (drawingTool_)
    {
    case DrawingTool::ObservationLine:
        addLinePoint(position);
        break;
    case DrawingTool::Pole:
        addPoleAt(position);
        break;
    case DrawingTool::Road:
        addRoadPoint(position);
        break;
    case DrawingTool::FacadeBan:
        addBanAt(position);
        break;
    case DrawingTool::Select:
        selectObject(position);
        break;

    case DrawingTool::ObservationPoint:
        addObservationPoint(position);
        break;

    case DrawingTool::Building:
        addBuildingCorner(position);
        break;

    case DrawingTool::Fence:
        addFencePoint(position);
        break;

    case DrawingTool::Camera:
        placeCamera(position);
        break;
    }
}

// Обновляет предварительное изображение строящегося объекта.
void MainWindow::updateDrawingPreview(PlanPoint position)
{
    if (banStart_)
    {
        if (const auto segment = project_.bannedSegment(banAt(position)))
            planView_->showFencePreview(*segment, false);
        return;
    }

    if (roadStart_)
    {
        const Road road{0, {*roadStart_, position}, roadWidth_->value()};
        planView_->previewRoad(road, project_.canPlaceRoad(road));
        return;
    }

    if (lineStart_)
    {
        planView_->showFencePreview({*lineStart_, position}, true);
        return;
    }

    if (firstBuildingCorner_)
    {
        planView_->showBuildingPreview(*firstBuildingCorner_, position);
        return;
    }

    if (fenceStart_)
    {
        const PlanSegment segment{*fenceStart_, position};
        planView_->showFencePreview(segment, project_.canPlaceFence(segment));
        return;
    }

    if (cameraOrigin_)
    {
        const auto angle = VisibilityCalculator::bearing(cameraOrigin_->position, position);

        if (angle)
            planView_->previewCamera(makeCamera(*angle),
                                     project_, sliceZ_->value());
    }
}

// Отменяет незавершённое построение или снимает выделение.
void MainWindow::cancelDrawing()
{
    if (firstBuildingCorner_ || cameraOrigin_ || fenceStart_ || lineStart_ || banStart_ || roadStart_ || selectedId_ != 0)
        selectDrawingTool(drawingTool_);
}

// Отменяет строящийся объект или последнее добавление.
void MainWindow::undoLastAction()
{
    if (firstBuildingCorner_ || cameraOrigin_ || fenceStart_ || lineStart_ || banStart_ || roadStart_)
    {
        cancelDrawing();
        return;
    }

    const auto* camera = selectedCamera();
    const PlanObjectId active = camera ? camera->id : 0;
    if (!project_.undoLastAction())
    {
        statusBar()->showMessage(tr("Нет действий для отмены."));
        return;
    }

    invalidateOptimization();
    syncCameraList(active);
    selectedId_ = 0;
    updateInspector();
    redrawPlan();
    statusBar()->showMessage(tr("Последнее действие отменено."));
}

// Возвращает камеру по строке списка покрытия.
const CameraPlacement* MainWindow::selectedCamera() const
{
    const int index = cameraList_->currentIndex() - 1;

    if (index < 0 || static_cast<std::size_t>(index) >= project_.cameras().size())
        return nullptr;

    return &project_.cameras()[static_cast<std::size_t>(index)];
}

// Использует общую высоту целей как начальную высоту среза.
void MainWindow::updateSliceHeight()
{
    if (sliceHeightEdited_ || project_.targets().empty())
        return;

    const auto heightOf = [](const ObservationTarget& target) {
        return std::visit([](const auto& shape) { return shape.heightMeters; }, target.geometry);
    };
    const auto& targets = project_.targets();
    const double height = heightOf(targets.front());
    const bool sameHeight = std::all_of(targets.begin(), targets.end(), [&](const auto& target) {
        return std::abs(heightOf(target) - height) <= 1e-6;
    });
    const QSignalBlocker blocker(sliceZ_);
    sliceZ_->setValue(sameHeight ? height : 1.5);
}

// Восстанавливает план и пересчитывает покрытие целей.
void MainWindow::redrawPlan()
{
    updateSliceHeight();
    planView_->clearPlan();

    for (const auto& road : project_.roads())
        planView_->drawRoad(road);

    for (const auto& building : project_.buildings())
        planView_->drawBuilding(building);

    for (const auto& fence : project_.fences())
        planView_->drawFence(fence);

    const auto* selected = selectedCamera();
    const std::optional<double> sliceHeight = selected ? std::optional<double>{sliceZ_->value()}
                                                       : std::nullopt;
    for (const auto& camera : project_.cameras())
        planView_->drawCamera(camera, &camera == selected, project_, sliceZ_->value());

    for (const auto& pole : project_.poles())
        planView_->drawPole(pole);

    for (const auto& ban : project_.facadeBans())
        if (const auto segment = project_.bannedSegment(ban))
            planView_->drawSegment(*segment, ban.id, true);

    const auto& cameras = project_.cameras();
    std::optional<VisibilityCalculator::ObstacleIndex> obstacles;
    if (!cameras.empty() && !project_.targets().empty())
        obstacles.emplace(project_.buildings(), project_.fences());

    // Проверяет точку на её высоте для выбранной камеры или всего комплекта.
    const auto covered = [&](const ObservationPoint& point) {
        if (!obstacles)
            return false;
        if (selected)
            return VisibilityCalculator::visible(*selected, point, *obstacles);
        return std::any_of(cameras.begin(), cameras.end(), [&](const CameraPlacement& camera) {
            return VisibilityCalculator::visible(camera, point, *obstacles);
        });
    };

    for (const auto& target : project_.targets())
    {
        if (const auto* point = std::get_if<ObservationPoint>(&target.geometry))
        {
            planView_->drawObservationPoint(*point, covered(*point), target.id, sliceHeight);
        }
        else if (const auto* line = std::get_if<ObservationLine>(&target.geometry))
        {
            for (std::size_t i = 1; i < line->centerline.size(); ++i)
                planView_->drawSegment({line->centerline[i - 1], line->centerline[i]},
                                       target.id, false);

            for (const auto& sample : Project::sampleLine(*line))
                planView_->drawObservationPoint(sample, covered(sample), target.id, sliceHeight);
        }
    }

    planView_->highlightSelection(selectedId_);
}

// Создаёт цель на высоте, выбранной в панели свойств.
void MainWindow::addObservationPoint(PlanPoint position)
{
    ObservationTarget target;
    target.label = "Точка наблюдения";
    target.geometry = ObservationPoint{position, targetZ_->value()};

    const auto id = project_.addTarget(std::move(target));

    if (!id)
    {
        statusBar()->showMessage(tr("Недопустимые параметры цели."));
        return;
    }

    invalidateOptimization();
    redrawPlan();

    statusBar()->showMessage(
        tr("Цель №%1   X = %2 м   Y = %3 м")
            .arg(static_cast<qulonglong>(*id))
            .arg(position.xMeters, 0, 'f', 2)
            .arg(position.yMeters, 0, 'f', 2));
}

// Формирует прямоугольное здание заданной высоты.
void MainWindow::addBuildingCorner(PlanPoint position)
{
    if (!firstBuildingCorner_)
    {
        firstBuildingCorner_ = position;
        statusBar()->showMessage(tr("Укажите противоположный угол здания."));
        return;
    }

    const PlanPoint first = *firstBuildingCorner_;
    const double left = std::min(first.xMeters, position.xMeters);
    const double right = std::max(first.xMeters, position.xMeters);
    const double bottom = std::min(first.yMeters, position.yMeters);
    const double top = std::max(first.yMeters, position.yMeters);

    if (left == right || bottom == top)
    {
        statusBar()->showMessage(tr("Площадь здания должна быть больше нуля."));
        return;
    }

    BuildingFootprint footprint;
    footprint.outerRing = {
        {left, bottom}, {right, bottom}, {right, top}, {left, top}
    };

    Building building;
    building.heightMeters = buildingZ_->value();
    building.footprints.push_back(std::move(footprint));

    const auto id = project_.addBuilding(std::move(building));

    if (!id)
    {
        statusBar()->showMessage(
            tr("Проверьте контур здания, расположение камер и ограждений."));
        return;
    }

    invalidateOptimization();
    firstBuildingCorner_.reset();
    redrawPlan();
    statusBar()->showMessage(tr("Здание добавлено. Укажите первый угол следующего."));
}

// Создаёт прямолинейное ограждение заданной высоты.
void MainWindow::addFencePoint(PlanPoint point)
{
    if (!fenceStart_)
    {
        fenceStart_ = point;
        planView_->showFencePreview({point, point}, true);
        statusBar()->showMessage(tr("Укажите конец ограждения. Esc — отмена."));
        return;
    }

    Fence fence;
    fence.segment = {*fenceStart_, point};
    fence.heightMeters = fenceZ_->value();

    const auto id = project_.addFence(fence);

    if (!id)
    {
        planView_->showFencePreview(fence.segment, false);
        statusBar()->showMessage(
            tr("Выберите отрезок ненулевой длины вне стен и контура здания."));
        return;
    }

    invalidateOptimization();
    fenceStart_.reset();
    redrawPlan();
    statusBar()->showMessage(tr("Ограждение добавлено."));
}

// Формирует камеру по параметрам панели.
CameraPlacement MainWindow::makeCamera(double angle) const
{
    CameraPlacement camera;
    camera.model.name = "Учебная модель";
    camera.model.rangeMeters = 20.0;
    camera.model.horizontalFovDegrees = 90.0;
    camera.model.verticalFovDegrees = vfov_->value();

    camera.pose = *cameraOrigin_;
    camera.pose.azimuthDegrees = angle;
    camera.pose.tiltDegrees = tilt_->value();

    return camera;
}

// Привязывает камеру к фасаду и фиксирует направление обзора.
void MainWindow::placeCamera(PlanPoint position)
{
    if (!cameraOrigin_)
    {
        constexpr double snapMeters = 0.5;

        const auto mount = project_.snapCameraMount(
            position, cameraZ_->value(), snapMeters);

        if (!mount)
        {
            statusBar()->showMessage(
                tr("Крепление недоступно. Проверьте положение и высоту фасада."));
            return;
        }

        if (project_.isMountForbidden(mount->position))
        {
            statusBar()->showMessage(tr("На этом участке фасада монтаж запрещён."));
            return;
        }

        cameraOrigin_ = *mount;
        planView_->previewCamera(makeCamera(0.0),
                                 project_, sliceZ_->value());

        statusBar()->showMessage(
            tr("Поверните камеру. Отпустите кнопку или щёлкните для установки."));
        return;
    }

    const auto angle = VisibilityCalculator::bearing(cameraOrigin_->position, position);

    if (!angle)
    {
        statusBar()->showMessage(tr("Отведите курсор от точки крепления."));
        return;
    }

    const auto id = project_.addCamera(makeCamera(*angle));
    cameraOrigin_.reset();
    planView_->hidePreview();

    if (!id)
    {
        statusBar()->showMessage(tr("Недопустимые параметры установки."));
        return;
    }

    invalidateOptimization();
    cameraList_->addItem(tr("Камера №%1").arg(static_cast<qulonglong>(*id)));
    cameraList_->setCurrentIndex(cameraList_->count() - 1);

    statusBar()->showMessage(tr("Камера установлена. Покрытие рассчитано."));
}

// Выбирает объект плана и обновляет его свойства.
void MainWindow::selectObject(PlanPoint point)
{
    planView_->setFocus();
    selectedId_ = planView_->objectAt(point, selectedId_);
    planView_->hidePreview();
    const int previousCamera = cameraList_->currentIndex();

    const auto& cameras = project_.cameras();
    const auto camera = std::find_if(
        cameras.begin(), cameras.end(),
        [this](const CameraPlacement& item) { return item.id == selectedId_; });

    if (camera != cameras.end())
    {
        const QSignalBlocker blocker(cameraList_);
        cameraList_->setCurrentIndex(static_cast<int>(camera - cameras.begin()) + 1);
    }

    updateInspector();
    if (cameraList_->currentIndex() != previousCamera)
        redrawPlan();
    else
        planView_->highlightSelection(selectedId_);
}

// Возвращает здание по идентификатору выделения.
const Building* MainWindow::selectedBuilding() const
{
    const auto& buildings = project_.buildings();
    const auto found = std::find_if(
        buildings.begin(), buildings.end(),
        [this](const Building& item) { return item.id == selectedId_; });

    return found != buildings.end() ? &*found : nullptr;
}

// Показывает параметры активного инструмента или выбранного объекта.
void MainWindow::updateInspector()
{
    for (auto* input : {cameraZ_, tilt_, vfov_, targetZ_, buildingZ_, fenceZ_,
                        editWidth_, editLength_, editHeight_,
                        lineStep_, lineHeight_, poleHeight_, roadWidth_})
    {
        properties_->setRowVisible(input, false);
    }

    apply_->hide();
    deleteButton_->hide();
    editHeight_->setReadOnly(false);
    editHeight_->setSpecialValueText(QString());
    propertiesMessage_->clear();
    propertiesMessage_->hide();

    switch (drawingTool_)
    {
    case DrawingTool::ObservationLine:
        propertiesTitle_->setText(tr("Линия наблюдения"));
        properties_->setRowVisible(lineHeight_, true);
        properties_->setRowVisible(lineStep_, true);
        return;
    case DrawingTool::Pole:
        propertiesTitle_->setText(tr("Монтажная опора"));
        properties_->setRowVisible(poleHeight_, true);
        return;
    case DrawingTool::FacadeBan:
        propertiesTitle_->setText(tr("Запрет на фасаде"));
        return;
    case DrawingTool::Road:
        propertiesTitle_->setText(tr("Новая дорога"));
        properties_->setRowVisible(roadWidth_, true);
        return;
    case DrawingTool::Building:
        propertiesTitle_->setText(tr("Новое здание"));
        properties_->setRowVisible(buildingZ_, true);
        return;

    case DrawingTool::Fence:
        propertiesTitle_->setText(tr("Новый забор"));
        properties_->setRowVisible(fenceZ_, true);
        return;

    case DrawingTool::ObservationPoint:
        propertiesTitle_->setText(tr("Новая точка наблюдения"));
        properties_->setRowVisible(targetZ_, true);
        return;

    case DrawingTool::Camera:
        propertiesTitle_->setText(tr("Новая камера"));

        for (auto* input : {cameraZ_, tilt_, vfov_})
            properties_->setRowVisible(input, true);

        return;

    case DrawingTool::Select:
        break;
    }

    QString name;
    double height = 0.0;
    double minimum = 0.0;

    if (const auto* building = selectedBuilding())
    {
        name = tr("Здание");
        height = building->heightMeters.value_or(0.0);
        minimum = building->heightMeters ? 0.001 : 0.0;
        if (!building->heightMeters)
        {
            editHeight_->setSpecialValueText(tr("Не задана"));
            propertiesMessage_->setText(
                tr("Высота здания не задана. Укажите значение перед сохранением."));
            propertiesMessage_->show();
        }

        if (const auto bounds = Project::rectangleBounds(*building))
        {
            const QSignalBlocker blockWidth(editWidth_);
            const QSignalBlocker blockLength(editLength_);

            editWidth_->setValue(bounds->end.xMeters - bounds->start.xMeters);
            editLength_->setValue(bounds->end.yMeters - bounds->start.yMeters);

            properties_->setRowVisible(editWidth_, true);
            properties_->setRowVisible(editLength_, true);
        }
    }

    for (const auto& fence : project_.fences())
    {
        if (fence.id == selectedId_)
        {
            name = tr("Забор");
            height = fence.heightMeters;
            minimum = 0.001;
        }
    }

    for (const auto& target : project_.targets())
    {
        if (target.id == selectedId_)
        {
            name = std::holds_alternative<ObservationLine>(target.geometry)
            ? tr("Линия наблюдения") : tr("Точка наблюдения");
            height = std::visit(
                [](const auto& shape) { return shape.heightMeters; }, target.geometry);
        }
    }

    for (const auto& camera : project_.cameras())
    {
        if (camera.id == selectedId_)
        {
            name = tr("Камера");
            height = camera.pose.heightMeters;
            if (camera.pose.poleId != 0)
            {
                editHeight_->setReadOnly(true);
                propertiesMessage_->setText(tr("Высота задаётся опорой №%1.")
                                                 .arg(static_cast<qulonglong>(camera.pose.poleId)));
                propertiesMessage_->show();
            }
        }
    }

    for (const auto& pole : project_.poles())
        if (pole.id == selectedId_)
        {
            name = tr("Опора");
            height = pole.heightMeters;
            minimum = 0.001;
        }

    for (const auto& ban : project_.facadeBans())
        if (ban.id == selectedId_)
        {
            propertiesTitle_->setText(tr("Запрет №%1")
                                          .arg(static_cast<qulonglong>(ban.id)));
            deleteButton_->show();
            return;
        }

    for (const auto& road : project_.roads())
    {
        if (road.id != selectedId_)
            continue;
        propertiesTitle_->setText(tr("Дорога №%1").arg(static_cast<qulonglong>(road.id)));
        const QSignalBlocker blocker(editWidth_);
        editWidth_->setValue(road.widthMeters);
        properties_->setRowVisible(editWidth_, true);
        apply_->show();
        deleteButton_->show();
        return;
    }

    if (name.isEmpty())
    {
        propertiesTitle_->setText(tr("Выберите объект на плане"));
        return;
    }

    propertiesTitle_->setText(
        tr("%1 №%2").arg(name).arg(static_cast<qulonglong>(selectedId_)));

    editHeight_->setRange(minimum, std::max(1000.0, height));
    editHeight_->setValue(height);
    properties_->setRowVisible(editHeight_, true);
    apply_->setVisible(!editHeight_->isReadOnly());
    deleteButton_->show();
}

// Рисует предполагаемый контур с закреплённым нижним левым углом.
void MainWindow::previewResize()
{
    for (const auto& road : project_.roads())
    {
        if (road.id != selectedId_)
            continue;
        Road draft = road;
        draft.widthMeters = editWidth_->value();
        planView_->previewRoad(draft, project_.canPlaceRoad(draft));
        return;
    }

    const auto* building = selectedBuilding();

    if (!building)
        return;

    const auto bounds = Project::rectangleBounds(*building);

    if (!bounds)
        return;

    const PlanPoint origin = bounds->start;
    const PlanPoint end{
        origin.xMeters + editWidth_->value(),
        origin.yMeters + editLength_->value()
    };

    planView_->showBuildingPreview(origin, end);
}

// Сохраняет свойства и пересчитывает покрытие после проверки.
void MainWindow::applyProperties()
{
    if (selectedId_ == 0)
        return;

    const auto road = std::find_if(project_.roads().begin(), project_.roads().end(),
                                   [this](const Road& item) { return item.id == selectedId_; });
    if (road != project_.roads().end())
    {
        if (!project_.setRoadWidth(selectedId_, editWidth_->value()))
        {
            propertiesMessage_->setText(tr("Проверьте ширину и пересечение со зданием."));
            propertiesMessage_->show();
            planView_->hidePreview();
            return;
        }
        invalidateOptimization();
        redrawPlan();
        updateInspector();
        statusBar()->showMessage(tr("Ширина дороги изменена."), 3000);
        return;
    }

    const auto* building = selectedBuilding();
    if (building && editHeight_->value() <= 0.0)
    {
        propertiesMessage_->setText(tr("Укажите высоту здания больше нуля."));
        propertiesMessage_->show();
        return;
    }

    bool saved = false;

    if (building && Project::rectangleBounds(*building))
    {
        saved = project_.resizeBuilding(
            selectedId_, editWidth_->value(), editLength_->value(), editHeight_->value());
    }
    else
    {
        saved = project_.setHeight(selectedId_, editHeight_->value());
    }

    if (!saved)
    {
        propertiesMessage_->setText(
            tr("Проверьте размеры и высоту. Новый контур должен проходить вне "
               "ограждений и установленных камер."));
        propertiesMessage_->show();
        planView_->hidePreview();
        return;
    }

    invalidateOptimization();
    updateInspector();
    redrawPlan();
    statusBar()->showMessage(tr("Свойства сохранены."), 3000);
}

// Создаёт линию по двум точкам с заданным шагом.
void MainWindow::addLinePoint(PlanPoint point)
{
    if (!lineStart_)
    {
        lineStart_ = point;
        statusBar()->showMessage(tr("Укажите конец линии. Esc — отмена."));
        return;
    }

    ObservationTarget target;
    target.label = "Линия наблюдения";
    target.geometry = ObservationLine{{*lineStart_, point},
                                      lineHeight_->value(), lineStep_->value()};
    if (!project_.addTarget(std::move(target)))
    {
        statusBar()->showMessage(tr("Проверьте длину и шаг. Максимум 4096 контрольных точек."));
        return;
    }

    invalidateOptimization();
    lineStart_.reset();
    redrawPlan();
    statusBar()->showMessage(tr("Линия наблюдения добавлена."), 3000);
}

// Добавляет опору с текущей высотой крепления.
void MainWindow::addPoleAt(PlanPoint point)
{
    if (!project_.addPole({0, point, poleHeight_->value()}))
    {
        statusBar()->showMessage(tr("Выберите место опоры вне здания."));
        return;
    }
    invalidateOptimization();
    redrawPlan();
    statusBar()->showMessage(tr("Монтажная опора добавлена."), 3000);
}

// Вычисляет запрещённый интервал на одном закреплённом ребре.
FacadeBan MainWindow::banAt(PlanPoint point) const
{
    FacadeBan ban = *banStart_;
    if (const auto segment = project_.facadeSegment(ban.facade))
    {
        const double end = Project::segmentFraction(*segment, point);
        ban.from = std::min(banStart_->from, end);
        ban.to = std::max(banStart_->from, end);
    }
    return ban;
}

// Прикрепляет начало запрета к фасаду и завершает интервал.
void MainWindow::addBanAt(PlanPoint point)
{
    if (!banStart_)
    {
        const auto edge = project_.facadeAt(point, planView_->facadePickTolerance());
        if (!edge)
        {
            statusBar()->showMessage(tr("Щёлкните ближе к краю здания."));
            return;
        }
        const auto segment = project_.facadeSegment(*edge);
        if (!segment)
            return;
        const double from = Project::segmentFraction(*segment, point);
        banStart_ = FacadeBan{0, *edge, from, from};
        statusBar()->showMessage(tr("Протяните запрет вдоль фасада. Esc — отмена."));
        return;
    }

    if (!project_.addFacadeBan(banAt(point)))
    {
        statusBar()->showMessage(tr("Участок слишком короткий или на нём уже установлена камера."));
        return;
    }
    invalidateOptimization();
    banStart_.reset();
    redrawPlan();
    statusBar()->showMessage(tr("Запрет монтажа добавлен."), 3000);
}

// Добавляет полосу дороги по двум точкам оси.
void MainWindow::addRoadPoint(PlanPoint point)
{
    if (!roadStart_)
    {
        roadStart_ = point;
        statusBar()->showMessage(tr("Укажите конец дороги. Esc — отмена."));
        return;
    }

    const Road road{0, {*roadStart_, point}, roadWidth_->value()};
    if (!project_.addRoad(road))
    {
        planView_->previewRoad(road, false);
        statusBar()->showMessage(tr("Проверьте длину, ширину и пересечение со зданием."));
        return;
    }
    invalidateOptimization();
    roadStart_.reset();
    redrawPlan();
    statusBar()->showMessage(tr("Дорога добавлена."), 3000);
}

// Обновляет список после удаления или восстановления камеры.
void MainWindow::syncCameraList(PlanObjectId active)
{
    const QSignalBlocker blocker(cameraList_);
    cameraList_->clear();
    cameraList_->addItem(tr("Все камеры"));

    int index = 0;
    for (const auto& camera : project_.cameras())
    {
        cameraList_->addItem(tr("Камера №%1").arg(static_cast<qulonglong>(camera.id)));
        if (camera.id == active)
            index = cameraList_->count() - 1;
    }
    cameraList_->setCurrentIndex(index);
}

// Удаляет объект выбранного инструмента и обновляет расчёт.
void MainWindow::deleteSelected()
{
    if (drawingTool_ != DrawingTool::Select || selectedId_ == 0)
        return;

    if (const auto* building = selectedBuilding())
    {
        const auto camerasOnWall = std::count_if(
            project_.cameras().begin(), project_.cameras().end(),
            [&](const CameraPlacement& camera) {
                return project_.facadeAt(camera.pose.position, 1e-7, building->id).has_value();
            });

        if (camerasOnWall > 0 && QMessageBox::question(this, tr("Удалить здание?"),
                                                       tr("Камер на фасаде: %1. Они сохранят свои координаты.").arg(static_cast<qlonglong>(camerasOnWall)),
                                                       QMessageBox::Yes | QMessageBox::No, QMessageBox::No) != QMessageBox::Yes)
            return;
    }

    const auto* camera = selectedCamera();
    const PlanObjectId active = camera ? camera->id : 0;
    const auto attached = std::count_if(project_.cameras().begin(), project_.cameras().end(),
                                        [this](const CameraPlacement& item) {
                                            return item.pose.poleId == selectedId_;
                                        });
    if (!project_.deleteObject(selectedId_))
        return;

    invalidateOptimization();
    selectedId_ = 0;
    syncCameraList(active);
    updateInspector();
    redrawPlan();
    const auto message = attached == 0
                             ? tr("Объект удалён. Ctrl+Z — восстановить.")
                             : tr("Опора удалена вместе с камерами (%1). Ctrl+Z — восстановить.")
                                   .arg(static_cast<qlonglong>(attached));
    statusBar()->showMessage(message, 3000);
};
