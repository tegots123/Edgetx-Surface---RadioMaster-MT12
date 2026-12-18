/*
 * Copyright (C) EdgeTX
 *
 * License GPLv2: http://www.gnu.org/licenses/gpl-2.0.html
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

// MT12 Surface: "Car" tab of the model editor. Edits the car type and the car
// settings the radio keeps in the model's User Data entry "car" (k=v; pairs,
// defaults left out). Same sections as CAR SETUP on the radio.

#pragma once

#include "modeledit.h"

#include <QMap>
#include <QString>

class QComboBox;
class CompoundItemModelFactory;
class FilteredItemModel;
class CarPreview;
class QListWidget;
class QLabel;
class QStackedWidget;
class QWidget;

class CarPanel : public ModelPanel
{
    Q_OBJECT

  public:
    CarPanel(QWidget * parent, ModelData & model, GeneralSettings & generalSettings, Firmware * firmware,
             CompoundItemModelFactory * sharedItemModels);
    virtual ~CarPanel();
    void update() override;

    struct Field;   // one car setting (table in car.cpp)

  private:
    QWidget * buildSection(int section);
    void load();
    void store();
  public:
    int value(const Field & f) const;
    int rawBits(const Field & f) const;
    int value(const char * key) const;

  private:
    void setValue(const Field & f, int v);
    void resetSection(int section);

    QMap<QString, QString> values;   // every key found, unknown ones kept
    QComboBox * carType = nullptr;
    QListWidget * sections = nullptr;
    QStackedWidget * pages = nullptr;
    QList<QWidget *> pageWidgets;
    bool lock = false;
    FilteredItemModel * switchModel = nullptr;
    QList<CarPreview *> previews;
    QMap<int, QLabel *> warnings;    // per section: channel or knob clashes
    void updateWarnings();
};
