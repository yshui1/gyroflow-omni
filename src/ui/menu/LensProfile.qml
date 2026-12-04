// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright © 2021-2022 Adrian <adrian.eddy at gmail>

import QtQuick
import QtQuick.Dialogs
import QtQuick.Controls as QQC
import QtQuick.Layouts

import "../components/"

MenuItem {
    id: root;
    text: qsTr("Lens profile");
    iconName: "lens";
    objectName: "lens";

    property int calibWidth: 0;
    property int calibHeight: 0;

    property int videoWidth: 0;
    property int videoHeight: 0;

    property real input_horizontal_stretch: 1;
    property real input_vertical_stretch: 1;

    property real cropFactor: 0;

    property bool lensProfilesListPrepared: false;
    property var distortionCoeffs: [];
    property string profileName;
    property string profileOriginalJson;
    property string profileChecksum;

    property bool fetched_from_github: false;
    property bool selected_manually: false;
    // `restoreLensProfile` shows the profile it puts back, but doesn't apply its settings again or close the panel
    property bool restoring: false;

    property bool isSony: false;

    FileDialog {
        id: fileDialog;
        property var extensions: ["json"];

        title: qsTr("Choose a lens profile")
        nameFilters: [qsTr("Lens profiles") + " (*.json" + (Qt.platform.os == "ios"? " *.txt" : "") + ")"];
        type: "lens";
        onAccepted: loadFile(fileDialog.selectedFile);
    }
    function loadFile(url: url): void {
        root.selected_manually = true;
        controller.load_lens_profile(url.toString());
    }

    FileDialog {
        id: zoomInputs;
        title: qsTr("Choose calibrations from the same zoom lens");
        fileMode: FileDialog.OpenFiles;
        nameFilters: [qsTr("Lens profiles") + " (*.json)"];
        type: "lens";
        onAccepted: {
            const files = Array.from(selectedFiles, file => file.toString());
            const result = JSON.parse(controller.inspect_zoom_calibrations(JSON.stringify(files)));
            if (result.error) {
                messageBox(Modal.Warning, result.error, [{ text: qsTr("OK"), accent: true }]);
                return;
            }
            zoomDialog.calibrations = result.anchors;
            zoomDialog.error = "";
            zoomDialog.open();
        }
    }
    FileDialog {
        id: zoomOutput;
        title: qsTr("Save zoom lens profile");
        fileMode: FileDialog.SaveFile;
        nameFilters: [qsTr("Lens profiles") + " (*.json)"];
        defaultSuffix: "json";
        type: "zoom-profile-output";
        onAccepted: {
            const result = controller.export_zoom_profile(selectedFile, JSON.stringify(zoomDialog.pendingAnchors));
            if (result) {
                zoomDialog.error = result;
                return;
            }
            zoomDialog.close();
            controller.load_profiles(true);
            window.showNotification(Modal.Info, qsTr("Zoom lens profile saved to %1").arg(filesystem.display_url(selectedFile)), Text.PlainText);
        }
    }
    QQC.Dialog {
        id: zoomDialog;
        anchors.centerIn: QQC.Overlay.overlay;
        width: Math.min(560 * dpiScale, window.width - 24 * dpiScale);
        title: qsTr("Create zoom lens profile");
        modal: true;
        property var calibrations: [];
        property var pendingAnchors: [];
        property string error: "";
        contentItem: ColumnLayout {
            spacing: 8 * dpiScale;
            BasicText {
                Layout.fillWidth: true;
                leftPadding: 0;
                text: qsTr("Confirm the recorded focal length for each calibration.");
                wrapMode: Text.WordWrap;
            }
            QQC.ScrollView {
                Layout.fillWidth: true;
                Layout.preferredHeight: Math.min(zoomRows.implicitHeight, window.height * 0.45);
                contentWidth: availableWidth;
                clip: true;
                ColumnLayout {
                    id: zoomRows;
                    width: parent.width;
                    height: implicitHeight;
                    spacing: 4 * dpiScale;
                    Repeater {
                        id: zoomFields;
                        model: zoomDialog.calibrations;
                        delegate: RowLayout {
                            required property var modelData;
                            property alias focal: focalField;
                            Layout.fillWidth: true;
                            BasicText {
                                Layout.fillWidth: true;
                                leftPadding: 0;
                                text: modelData.name;
                                textFormat: Text.PlainText;
                                elide: Text.ElideMiddle;
                                Accessible.description: text;
                            }
                            NumberField {
                                id: focalField;
                                Layout.preferredWidth: 88 * dpiScale;
                                precision: 2;
                                unit: "mm";
                                value: modelData.focal_length || 0;
                                from: 0;
                                Accessible.name: qsTr("Focal length in millimetres for %1").arg(modelData.name);
                                tooltip: modelData.labeled_focal_length && modelData.labeled_focal_length !== modelData.focal_length
                                    ? qsTr("The profile label says %1 mm. The video identifier reports %2 mm.")
                                        .arg(modelData.labeled_focal_length).arg(modelData.focal_length)
                                    : "";
                            }
                        }
                    }
                }
            }
            BasicText {
                Layout.fillWidth: true;
                leftPadding: 0;
                visible: !!zoomDialog.error;
                text: zoomDialog.error;
                textFormat: Text.PlainText;
                wrapMode: Text.WordWrap;
            }
            RowLayout {
                Layout.alignment: Qt.AlignRight;
                Button { text: qsTr("Cancel"); onClicked: zoomDialog.close(); }
                Button {
                    text: qsTr("Save profile…");
                    accent: true;
                    onClicked: {
                        const anchors = [];
                        for (let i = 0; i < zoomFields.count; ++i) {
                            const field = zoomFields.itemAt(i).focal;
                            if (!field.acceptableInput || field.value <= 0) {
                                zoomDialog.error = qsTr("Enter a positive focal length for %1.").arg(zoomDialog.calibrations[i].name);
                                field.forceActiveFocus();
                                return;
                            }
                            anchors.push([zoomDialog.calibrations[i].url, field.value]);
                        }
                        const result = JSON.parse(controller.zoom_profile_filename(JSON.stringify(anchors)));
                        if (result.error) {
                            zoomDialog.error = result.error;
                            return;
                        }
                        zoomDialog.error = "";
                        zoomDialog.pendingAnchors = anchors;
                        const folder = controller.zoom_profile_folder() || zoomInputs.currentFolder;
                        zoomOutput.currentFolder = folder;
                        zoomOutput.selectedFile = filesystem.get_file_url(folder, result.filename, false);
                        zoomOutput.open();
                    }
                }
            }
        }
    }

    function loadGyroflow(obj: var): void {
        if (typeof obj.light_refraction_coefficient !== "undefined") {
            isUnderwater.checked = Math.round(+obj.light_refraction_coefficient * 1000) == 1330;
        }
        const stab = obj.stabilization || { };
        if (stab.hasOwnProperty("lens_metadata_delay_frames")) {
            lensDelay.value = +stab.lens_metadata_delay_frames;
        }
        if (stab.hasOwnProperty("lens_breathing_enabled")) {
            lensBreathing.checked = !!stab.lens_breathing_enabled;
        }
        // The core settled it on import: a project from before it draws rectilinear, a preset without it leaves it alone
        outputProjection.setValue(controller.output_projection);
    }

    Component.onCompleted: {
        controller.load_profiles(true);

        QT_TRANSLATE_NOOP("TableList", "Camera");
        QT_TRANSLATE_NOOP("TableList", "Lens");
        QT_TRANSLATE_NOOP("TableList", "Setting");
        QT_TRANSLATE_NOOP("TableList", "Additional info");
        QT_TRANSLATE_NOOP("TableList", "Dimensions");
        QT_TRANSLATE_NOOP("TableList", "Calibrated by");
        QT_TRANSLATE_NOOP("TableList", "Focal length");
        QT_TRANSLATE_NOOP("TableList", "Crop factor");
        QT_TRANSLATE_NOOP("TableList", "Asymmetrical");
        QT_TRANSLATE_NOOP("TableList", "Distortion model");
        QT_TRANSLATE_NOOP("TableList", "Digital lens");
        QT_TRANSLATE_NOOP("TableList", "Output projection");
    }
    Timer {
        id: profilesUpdateTimer;
        interval: 1000;
        property bool fromDisk: true;
        onTriggered: controller.load_profiles(fromDisk);
    }
    Connections {
        target: controller;
        function onTelemetry_loaded(is_main_video: bool, filename: string, camera: string, additional_data: var): void {
            root.isSony = (camera || "").startsWith("Sony");
            if (is_main_video) {
                // Every file starts from the defaults (see `StabilizationParams::clear`): breathing compensation on,
                // no lens metadata delay. A project file loaded afterwards overrides them through loadGyroflow.
                lensBreathing.checked = controller.lens_breathing_enabled;
                lensDelay.value = controller.lens_metadata_delay_frames;
                outputProjection.setValue(controller.output_projection);
            }
            // A generated lens stays for the next file like any profile, made again for its size, at the focal length of
            // the new file's lens metadata where it has one (an anamorphic adapter on a Sony lens)
            if (focalLengthOnly.checked && is_main_video) {
                focalLengthOnly.inAdvanced = false; // The profile it was ticked over was the previous file's
                focalLengthOnly.fillFromMetadata();
                focalLengthOnly.load();
            }
        }
        function onLens_metadata_delay_changed(): void {
            lensDelay.value = controller.lens_metadata_delay_frames;
        }
        function onLens_delay_estimated(delay_frames: int, correlation: real): void {
            if (correlation > 0) {
                lensDelay.value = delay_frames;
            } else {
                messageBox(Modal.Warning, qsTr("The lens metadata delay could not be estimated. The clip needs a zoom recorded in the lens metadata, and the picture has to follow it clearly."), [ { text: qsTr("Ok"), accent: true } ]);
            }
        }
        function onAll_profiles_loaded(): void {
            if (!lensProfilesListPrepared) { // If it's the first load
                controller.request_profile_ratings();
            }

            lensProfilesListPrepared = true;

            root.loadFavorites();
            if (!root.fetched_from_github) {
                root.fetched_from_github = true;
                controller.fetch_profiles_from_github();
            }
        }
        function onLens_profiles_updated(fromDisk: bool): void {
            profilesUpdateTimer.fromDisk = fromDisk;
            profilesUpdateTimer.start();
        }
        function onLens_profile_loaded(json_str: string, filepath: string, checksum: string): void {
            if (json_str) {
                const obj = JSON.parse(json_str);
                if (obj) {
                    let lensInfo = {
                        "Camera":          obj.camera_brand + " " + obj.camera_model,
                        "Lens":            obj.lens_model,
                        "Setting":         obj.camera_setting,
                        "Additional info": obj.note,
                        "Dimensions":      obj.calib_dimension.w + "x" + obj.calib_dimension.h,
                        "Calibrated by":   obj.calibrated_by
                    };

                    const zoomLengths = Object.entries(obj.interpolations || {}).map(([key, anchor]) => {
                        const mm = +(anchor && anchor.focal_length);
                        return Math.abs(+key - mm) < 0.000001 ? mm : 0;
                    }).filter(mm => mm > 0);
                    if (zoomLengths.length >= 2) {
                        lensInfo["Focal length"] = qsTr("%1–%2 mm").arg(Math.min(...zoomLengths)).arg(Math.max(...zoomLengths));
                    } else if (+obj.focal_length > 0) {
                        lensInfo["Focal length"] = obj.focal_length.toFixed(2) + " mm";
                    }
                    if (+obj.crop_factor  > 0) lensInfo["Crop factor"]  = obj.crop_factor.toFixed(2) + "x";
                    if (obj.asymmetrical) lensInfo["Asymmetrical"] = qsTr("Yes");
                    if (obj.distortion_model && obj.distortion_model != "opencv_fisheye") lensInfo["Distortion model"] = obj.distortion_model;
                    if (obj.digital_lens) lensInfo["Digital lens"] = obj.digital_lens;
                    lensInfo["Output projection"] = outputProjection.text;

                    const focalLengthOnlyMm = root.focalLengthOnlyOf(obj);
                    focalLengthOnly.sync(focalLengthOnlyMm, !!obj.official, obj.input_horizontal_stretch, obj.input_vertical_stretch);
                    if (focalLengthOnlyMm > 0) { // The checkbox tells the rest
                        lensInfo = { "Dimensions": lensInfo["Dimensions"], "Output projection": lensInfo["Output projection"] };
                    }

                    info.model = lensInfo;

                    root.cropFactor = +obj.crop_factor;

                    if (!root.selected_manually && !root.restoring &&
                           (obj.calibrated_by == "Eddy" ||
                            obj.calibrated_by == "GoPro" ||
                            obj.calibrated_by == "DJI" ||
                            obj.calibrated_by == "Xtra" ||
                            obj.calibrated_by == "Insta360" ||
                            obj.calibrated_by == "Canon" ||
                            obj.calibrated_by == "Sony")) {
                        root.opened = false;
                        window.motionData.opened = false;
                    }

                    officialInfo.show = !obj.official && !settings.value("rated-profile-" + checksum, false);
                    officialInfo.canRate = true;
                    officialInfo.thankYou = false;
                    root.profileName = (filepath || obj.name || "").replace(/^.*?[\/\\]([^\/\\]+?)$/, "$1");
                    root.profileOriginalJson = json_str;
                    root.profileChecksum = checksum;

                    if (!root.restoring) {
                        if (obj.output_dimension && obj.output_dimension.w > 0 && (window.exportSettings.outWidth != obj.output_dimension.w || window.exportSettings.outHeight != obj.output_dimension.h)) {
                            Qt.callLater(window.exportSettings.lensProfileLoaded, obj.output_dimension.w, obj.output_dimension.h);
                        }
                        if (+obj.frame_readout_time && Math.abs(+obj.frame_readout_time) > 0) {
                            window.stab.setFrameReadoutTime(obj.frame_readout_time, obj.frame_readout_direction);
                        }
                        if (+obj.gyro_lpf && Math.abs(+obj.gyro_lpf) > 0) {
                            window.motionData.setGyroLpf(obj.gyro_lpf);
                        }
                        if (obj.sync_settings && Object.keys(obj.sync_settings).length > 0) {
                            window.sync.loadGyroflow({
                                synchronization: obj.sync_settings
                            });
                        }
                    }

                    root.input_horizontal_stretch = obj.input_horizontal_stretch > 0.01? obj.input_horizontal_stretch : 1.0;
                    root.input_vertical_stretch   = obj.input_vertical_stretch   > 0.01? obj.input_vertical_stretch   : 1.0;

                    // Rounded: a calibration on the de-squeezed frame has a size in whole pixels
                    root.calibWidth  = Math.round(obj.calib_dimension.w / root.input_horizontal_stretch);
                    root.calibHeight = Math.round(obj.calib_dimension.h / root.input_vertical_stretch);
                    const coeffs = obj.fisheye_params.distortion_coeffs;
                    root.distortionCoeffs = coeffs;
                    const mtrx = obj.fisheye_params.camera_matrix;
                    k1.setInitialValue(coeffs[0] || 0.0);
                    k2.setInitialValue(coeffs[1] || 0.0);
                    k3.setInitialValue(coeffs[2] || 0.0);
                    k4.setInitialValue(coeffs[3] || 0.0);
                    fx.setInitialValue(mtrx[0][0]);
                    fy.setInitialValue(mtrx[1][1]);
                    cx.setInitialValue(mtrx[0][2]);
                    cy.setInitialValue(mtrx[1][2]);

                    // Set asymmetrical lens center bias
                    /*if (obj.asymmetrical) {
                        console.log(-((mtrx[0][2] / (obj.calib_dimension.w / 2.0)) - 1.0));
                        console.log(-((mtrx[1][2] / (obj.calib_dimension.h / 2.0)) - 1.0));
                    }*/
                    // If focal length in pixels is large, it's more likely that Almeida pose estimator will yield better results
                    if (mtrx[0][0] > 10000 && !root.restoring) {
                        window.sync.poseMethod.currentIndex = 1; // Almeida
                    }
                }
                Qt.callLater(controller.recompute_threaded);
            } else { // `controller.clear_lens_profile`, or a project saved with none
                root.lensCleared();
            }
        }
    }

    // The 35 mm equivalent focal length of a profile without any distortion (`controller.load_focal_length_profile`
    // makes them), or 0 for a calibrated one. An anamorphic one is calibrated on the de-squeezed frame, with the focal
    // length of the spherical axis both ways: the 35 mm equivalent is against the recorded frame's diagonal
    function focalLengthOnlyOf(obj: var): real {
        const coeffs = obj.fisheye_params?.distortion_coeffs || [];
        const mtrx   = obj.fisheye_params?.camera_matrix || [];
        if (obj.distortion_model != "opencv_standard" || coeffs.some(x => x != 0) || mtrx.length != 3 || obj.interpolations) return 0;
        const sx = obj.input_horizontal_stretch > 0.01? obj.input_horizontal_stretch : 1.0;
        const sy = obj.input_vertical_stretch   > 0.01? obj.input_vertical_stretch   : 1.0;
        const w = Math.max(1, obj.calib_dimension.w), h = Math.max(1, obj.calib_dimension.h);
        // The recorded size, and the focal length in the de-squeezed frame (`generic_lens::squeezed_layout` scaled it
        // with the calibration size's rounding)
        const rw = Math.max(1, Math.round(w / sx)), rh = Math.max(1, Math.round(h / sy));
        const f = mtrx[0][0] * rw * sx / w;
        return f * Math.sqrt(36*36 + 24*24) / Math.sqrt(rw*rw + rh*rh);
    }
    // Unticked: the unofficial profile it was ticked over comes back (`controller.restore_lens_profile`), or no profile
    function restoreLensProfile(): void {
        root.restoring = true;
        controller.restore_lens_profile();
        root.restoring = false;
        if (!controller.lens_loaded) root.lensCleared();
    }
    function lensCleared(): void {
        focalLengthOnly.syncNone();
        info.model = ({});
        officialInfo.show = false;
        root.calibWidth = 0;
        root.calibHeight = 0;
        root.cropFactor = 0;
        root.input_horizontal_stretch = 1;
        root.input_vertical_stretch = 1;
    }

    property int currentVideoAspectRatio: Math.round((root.videoWidth / Math.max(1, root.videoHeight)) * 1000);
    property int currentVideoAspectRatioSwapped: Math.round((root.videoHeight / Math.max(1, root.videoWidth)) * 1000);

    property var favorites: ({});
    function loadFavorites(): void {
        const list = settings.value("lensProfileFavorites", "");
        let fav = {};
        for (const x of list.split(",")) {
            if (x)
                fav[x] = 1;
        }
        favorites = fav;
    }
    function updateFavorites(): void {
        settings.setValue("lensProfileFavorites", Object.keys(favorites).filter(v => v).join(","));
    }

    SearchField {
        id: search;
        placeholderText: qsTr("Search...");
        height: 25 * dpiScale;
        width: parent.width;
        topPadding: 5 * dpiScale;
        profilesMenu: root;
        onSelected: (item) => {
            const lensPathOrId = item[1];
            if (lensPathOrId.endsWith(".gyroflow")) {
                window.videoArea.loadGyroflowData(JSON.parse(controller.get_preset_contents(lensPathOrId)), 0);
            } else {
                root.selected_manually = true;
                controller.load_lens_profile(lensPathOrId);
            }
        }
        popup.lv.delegate: LensProfileSearchDelegate {
            popup: search.popup;
            profilesMenu: root;
        }
    }
    Flow {
        anchors.horizontalCenter: parent.horizontalCenter;
        // Side by side when they fit, one under the other in a narrow panel
        width: Math.min(parent.width, openProfileButton.width + createProfileButton.width + spacing);
        spacing: 10 * dpiScale;
        Button {
            id: openProfileButton;
            text: qsTr("Open file");
            iconName: "file-empty"
            onClicked: fileDialog.open2();
        }
        Button {
            id: createProfileButton;
            text: qsTr("Create new");
            iconName: "plus";
            icon.width: 15 * dpiScale;
            icon.height: 15 * dpiScale;
            property var calibratorWnd: null;
            onClicked: {
                if (!calibratorWnd) {
                    ui_tools.init_calibrator();
                    calibratorWnd = Qt.createComponent("../Calibrator.qml").createObject(main_window)
                    calibratorWnd.show();
                    calibratorWnd.closing.connect(function(e) {
                        calibratorWnd.destroy();
                        calibratorWnd = null;
                    })
                }
            }
        }
    }
    Button {
        anchors.horizontalCenter: parent.horizontalCenter;
        text: qsTr("Create zoom profile");
        onClicked: zoomInputs.open2();
    }

    // The checkbox below is here for a file with no profile, and in Advanced (`focalLengthOnlyAdvanced`) over an unofficial one
    Item {
        id: focalLengthOnlyMain;
        width: parent.width;
        height: childrenRect.height;
        visible: focalLengthOnly.shown && !focalLengthOnly.inAdvanced;
    }
    CheckBoxWithContent {
        id: focalLengthOnly;
        parent: focalLengthOnly.inAdvanced? focalLengthOnlyAdvanced : focalLengthOnlyMain;
        text: qsTr("No distortion, focal length only");
        tooltip: qsTr("Instead of a lens profile, use a lens without any distortion, of this focal length.") + "\n" +
                 qsTr("Use only if your video is already undistorted (via a rectilinear lens or in-camera processing).");
        // Offered with no profile, over an unofficial one (in Advanced) and over its own, which stays where it was ticked.
        // Set by `sync` rather than bound to the lens: just unticked, it's still over its own profile until the one it
        // puts back is loaded, and mustn't hide or move under the click
        property bool offered: true;
        property bool inAdvanced: false;
        // Also with a focal length in the lens metadata of every frame (Sony), for an anamorphic adapter it knows nothing
        // of: the generated profile then declares the metadata's starting millimetres, so a zoom is followed relative to
        // them (`controller.load_focal_length_profile`), and the metadata's distortion gives way to none
        readonly property bool shown: window.videoArea.vid.loaded && !controller.loading_gyro_in_progress && offered;
        property bool syncing: false;
        cb.onCheckedChanged: {
            if (focalLengthOnly.syncing) return;
            if (focalLengthOnly.checked) { focalLengthOnly.fillFromMetadata(); focalLengthOnly.load(); }
            else root.restoreLensProfile();
        }
        // The anamorphic squeeze picked (1 = spherical), and whether it squeezes the recorded sensor's height
        readonly property var squeezeOptions: [1.0, 1.25, 1.33, 1.5, 1.55, 1.6, 1.65, 1.8, 2.0];
        readonly property real squeeze: squeezeRatio.currentIndex >= squeezeOptions.length? customSqueeze.value : squeezeOptions[squeezeRatio.currentIndex];
        readonly property bool squeezeVertical: squeezeDirection.currentIndex == 1;
        // The 35 mm equivalent of the lens metadata's focal length, where the clip has its sensor size (Sony), as the
        // focal length: of the spherical axis for an anamorphic adapter, whose taking lens the camera reports
        function fillFromMetadata(): void {
            const mm = controller.metadata_focal_length_35mm();
            if (mm > 0) {
                focalLengthOnly.syncing = true;
                focalLength.value = Math.round(mm * 10) / 10;
                focalLengthOnly.syncing = false;
            }
        }
        function load(): void {
            controller.load_focal_length_profile(focalLength.value, focalLengthOnly.squeeze, focalLengthOnly.squeezeVertical);
        }
        // Shows the lens that's loaded (`focalLengthOnlyOf`), without loading anything: a generated one of this focal
        // length, or for 0 a calibrated one, which has it in Advanced when it's unofficial and nowhere when it's official.
        // A generated one's stretch is its squeeze
        function sync(focal_length: real, official: bool, stretch_h: real, stretch_v: real): void {
            focalLengthOnly.syncing = true;
            if (focal_length > 0) {
                // Ticked by a project or for the file before, not over a profile here: unticking leaves none
                if (!focalLengthOnly.checked) focalLengthOnly.inAdvanced = false;
                focalLengthOnly.offered = true;
                // The value comes back from the profile while it's being typed: only rounding apart, it's left alone
                if (Math.abs(focalLength.value - focal_length) > 1e-6) focalLength.value = focal_length;
                const sh = stretch_h > 0.01? stretch_h : 1.0, sv = stretch_v > 0.01? stretch_v : 1.0;
                const squeeze = Math.max(sh, sv);
                if (Math.abs(squeeze - focalLengthOnly.squeeze) > 1e-6) {
                    const index = focalLengthOnly.squeezeOptions.findIndex(x => Math.abs(x - squeeze) < 1e-6);
                    if (index < 0) customSqueeze.value = squeeze;
                    squeezeRatio.currentIndex = index < 0? focalLengthOnly.squeezeOptions.length : index;
                }
                if (squeeze > 1.0 + 1e-6) squeezeDirection.currentIndex = sv > sh? 1 : 0;
            } else {
                focalLengthOnly.offered = !official;
                focalLengthOnly.inAdvanced = true;
            }
            focalLengthOnly.checked = focal_length > 0;
            focalLengthOnly.syncing = false;
        }
        function syncNone(): void {
            focalLengthOnly.syncing = true;
            focalLengthOnly.offered = true;
            focalLengthOnly.inAdvanced = false;
            focalLengthOnly.checked = false;
            focalLengthOnly.syncing = false;
        }

        Label {
            position: Label.LeftPosition;
            text: qsTr("Focal length (35 mm equiv.)");
            tooltip: qsTr("The focal length with the same field of view on a full frame (36x24 mm) sensor: the focal length of the lens multiplied by the crop factor of the sensor.");
            NumberField {
                id: focalLength;
                width: parent.width;
                height: 25 * dpiScale;
                unit: qsTr("mm");
                precision: 1;
                value: 24;
                from: 0.1;
                onValueChanged: if (focalLengthOnly.checked && !focalLengthOnly.syncing) focalLengthTimer.restart();
            }
        }
        Timer {
            id: focalLengthTimer;
            interval: 200;
            onTriggered: if (focalLengthOnly.checked) focalLengthOnly.load();
        }
        Label {
            position: Label.LeftPosition;
            text: qsTr("Anamorphic squeeze");
            tooltip: qsTr("The squeeze of an anamorphic lens or adapter, None for a spherical lens. The focal length is then the one of the lens's spherical axis. The video is rendered de-squeezed.");
            ComboBox {
                id: squeezeRatio;
                model: [qsTr("None"), "1.25x", "1.33x", "1.5x", "1.55x", "1.6x", "1.65x", "1.8x", "2x", qsTr("Custom")];
                font.pixelSize: 12 * dpiScale;
                width: parent.width;
                currentIndex: 0;
                onCurrentIndexChanged: if (focalLengthOnly.checked && !focalLengthOnly.syncing) focalLengthTimer.restart();
            }
        }
        Label {
            position: Label.LeftPosition;
            text: qsTr("Custom squeeze");
            visible: squeezeRatio.currentIndex >= focalLengthOnly.squeezeOptions.length;
            NumberField {
                id: customSqueeze;
                width: parent.width;
                height: 25 * dpiScale;
                unit: "x";
                precision: 3;
                value: 1.333;
                from: 1.0;
                to: 3.0;
                onValueChanged: if (focalLengthOnly.checked && !focalLengthOnly.syncing) focalLengthTimer.restart();
            }
        }
        Label {
            position: Label.LeftPosition;
            text: qsTr("Squeeze direction");
            tooltip: qsTr("The axis of the recorded sensor the lens squeezes, before the video rotation.") + "\n" +
                     qsTr("Horizontal: the lens upright on the camera, also with the camera on its side.") + "\n" +
                     qsTr("Vertical: a vertical anamorphic lens, or Vertiscope (the camera turned 90° and the lens turned back on its mount).");
            visible: squeezeRatio.currentIndex > 0;
            ComboBox {
                id: squeezeDirection;
                model: [qsTr("Horizontal"), qsTr("Vertical (Vertiscope)")];
                font.pixelSize: 12 * dpiScale;
                width: parent.width;
                currentIndex: 0;
                onCurrentIndexChanged: if (focalLengthOnly.checked && !focalLengthOnly.syncing) focalLengthTimer.restart();
            }
        }
    }

    InfoMessageSmall {
        id: officialInfo;
        type: InfoMessage.Warning;
        show: false;
        property bool canRate: true;
        property bool thankYou: false;
        text: qsTr("This lens profile is unofficial, we can't guarantee its correctness. Use at your own risk.") + (canRate? "<br>" +
              qsTr("Rate this profile: [Good] | [Bad]")
              .replace(/\[(.*?)\]/, "<a href=\"#good\">$1</a>")
              .replace(/\[(.*?)\]/, "<a href=\"#bad\">$1</a>") : (thankYou? "<br>" + qsTr("Thank you for rating this profile.") : ""));

        MouseArea {
            anchors.fill: parent;
            cursorShape: parent.t.hoveredLink? Qt.PointingHandCursor : Qt.ArrowCursor;
            acceptedButtons: Qt.NoButton;
        }
        Connections {
            target: officialInfo.t;
            function onLinkActivated(link: url): void {
                controller.rate_profile(root.profileName, root.profileOriginalJson, root.profileChecksum, link === "#good");
                if (link === "#good")
                    settings.setValue("rated-profile-" + root.profileChecksum, true);
                officialInfo.thankYou = true;
                officialInfo.canRate = false;
                tyTimer.start();
            }
        }
        Timer {
            id: tyTimer;
            interval: 5000;
            onTriggered: officialInfo.thankYou = false;
        }
    }

    InfoMessageSmall {
        type: lensRatio != videoRatio? InfoMessage.Error : InfoMessage.Warning;
        show: root.calibWidth > 0 && root.videoWidth > 0 && (root.calibWidth != root.videoWidth || root.calibHeight != root.videoHeight);
        property string lensRatio: (root.calibWidth / Math.max(1, root.calibHeight)).toFixed(3);
        property string videoRatio: (root.videoWidth / Math.max(1, root.videoHeight)).toFixed(3);
        text: lensRatio != videoRatio? qsTr("Lens profile aspect ratio doesn't match the file aspect ratio. The result will not look correct.") :
                                       qsTr("Lens profile dimensions don't match the file dimensions. The result may not look correct.");
    }

    TableList {
        id: info;
        copyable: true;
        model: ({ })
        editableFields: ({
            "Output projection": {
                "type": "choice",
                "options": outputProjection.options,
                "tooltips": outputProjection.tooltips,
                "value": function() { return outputProjection.currentIndex; },
                "onChange": function(index) { outputProjection.currentIndex = index; }
            }
        });
    }

    QtObject {
        id: outputProjection;
        // Index -> `OutputProjection` as i32, -1 is "Automatic" (`projection::AUTOMATIC`)
        property var values: [0, 1, 2, 3, 4, -1];
        property var options: [QT_TRANSLATE_NOOP("Popup", "Rectilinear"), QT_TRANSLATE_NOOP("Popup", "Stereographic"), QT_TRANSLATE_NOOP("Popup", "Equidistant"), QT_TRANSLATE_NOOP("Popup", "Equisolid angle"), QT_TRANSLATE_NOOP("Popup", "Orthographic"), QT_TRANSLATE_NOOP("Popup", "Automatic")];
        property var tooltips: ([
            qsTr("Straight lines stay straight. A lens that sees more than 180° can't be shown whole, so its edges are cropped."),
            qsTr("Fisheye that keeps shapes natural but bends straight lines. Shows the whole picture of a lens wider than 180°."),
            qsTr("Fisheye where the distance from the center is proportional to the angle. Shows the whole picture of a lens wider than 180°."),
            qsTr("Fisheye that keeps areas in proportion. Shows the whole picture of a lens wider than 180°."),
            qsTr("Fisheye that compresses the edges strongly. Shows at most 180°."),
            qsTr("Rectilinear, or stereographic when the lens sees more than 180°.")
        ]);
        property int currentIndex: 0;
        property string text: qsTranslate("Popup", options[currentIndex]);
        function setValue(v: int): void {
            const i = values.indexOf(v);
            currentIndex = i >= 0? i : 0;
        }
        onCurrentIndexChanged: controller.output_projection = values[currentIndex];
        onTextChanged: if (info.model.hasOwnProperty("Output projection")) info.updateEntry("Output projection", text);
    }

    CheckBox {
        id: lensBreathing;
        text: qsTr("Lens breathing compensation");
        visible: controller.has_lens_breathing;
        tooltip: qsTr("Keeps the field of view constant while focusing, using the lens breathing data recorded by the camera.");
        checked: controller.lens_breathing_enabled;
        onCheckedChanged: controller.lens_breathing_enabled = checked;
    }

    AdvancedSection {
        btn.text: qsTr("Advanced");
        visible: Object.keys(info.model).length > 0

        Item {
            id: focalLengthOnlyAdvanced;
            width: parent.width;
            height: childrenRect.height;
            visible: focalLengthOnly.shown && focalLengthOnly.inAdvanced;
        }
        CheckBox {
            id: isUnderwater;
            text: qsTr("Lens is under water");
            checked: false;
            tooltip: qsTr("Enable if you're filming under water. This will adjust the refraction coefficient.");
            property bool keyframesEnabled: false;

            onCheckedChanged: {
                controller.light_refraction_coefficient = checked? 1.33 : 1.0;
                if (keyframesEnabled) {
                    controller.set_keyframe("LightRefractionCoeff", window.videoArea.timeline.getTimestampUs(), checked? 1.33 : 1.0);
                }
            }
            ContextMenuMouseArea {
                cursorShape: Qt.ibeam;
                underlyingItem: isUnderwater;
                onContextMenu: (isHold, x, y) => menuLoader.popup(isUnderwater, x, y);
            }

            Component {
                id: isUnderwaterMenu;
                Menu {
                    font.pixelSize: 11.5 * dpiScale;
                    Action {
                        iconName: "keyframe";
                        text: qsTr("Enable keyframing");
                        checked: isUnderwater.keyframesEnabled;
                        onTriggered: {
                            checked = !checked;
                            isUnderwater.keyframesEnabled = checked;
                            if (!checked) {
                                controller.clear_keyframes_type("LightRefractionCoeff");
                            }
                        }
                    }
                    Action {
                        iconName: "plus";
                        enabled: isUnderwater.keyframesEnabled;
                        text: qsTr("Add keyframe");
                        onTriggered: controller.set_keyframe("LightRefractionCoeff", window.videoArea.timeline.getTimestampUs(), isUnderwater.checked? 1.33 : 1.0);
                    }
                }
            }
            ContextMenuLoader {
                id: menuLoader;
                sourceComponent: isUnderwaterMenu
            }
        }

        Label {
            text: qsTr("Lens metadata delay");
            position: Label.LeftPosition;
            visible: root.isSony;
            tooltip: qsTr("How many frames later than the picture the lens reports its focal length. It depends on the lens, not on the frame rate: some report two frames late.") + "\n" +
                     qsTr("\"Analyze\" measures it on the zooms recorded in this clip. Positive values read the lens metadata later.");
            Row {
                width: parent.width;
                spacing: 5 * dpiScale;
                NumberField {
                    id: lensDelay;
                    from: -30;
                    to: 30;
                    unit: qsTr("frames");
                    precision: 0;
                    font.pixelSize: 11 * dpiScale;
                    width: parent.width - analyzeLensDelay.width - parent.spacing;
                    anchors.verticalCenter: parent.verticalCenter;
                    value: controller.lens_metadata_delay_frames;
                    defaultValue: 0;
                    onValueChanged: controller.lens_metadata_delay_frames = Math.round(value);
                }
                LinkButton {
                    id: analyzeLensDelay;
                    text: qsTr("Analyze");
                    leftPadding: 6 * dpiScale;
                    rightPadding: 6 * dpiScale;
                    enabled: !controller.sync_in_progress && window.videoArea.vid.loaded;
                    anchors.verticalCenter: parent.verticalCenter;
                    onClicked: controller.start_autosync("0", window.sync.getSettingsJson(), "estimate_lens_delay");
                }
            }
        }

        component SmallNumberField: NumberField {
            property bool preventChange2: true;
            width: parent.width / 2;
            precision: 12;
            property string param: "  ";
            tooltip: param[0] + "<font size=\"1\">" + param[1] + "</font>"
            font.pixelSize: 11 * dpiScale;
            onValueChanged: {
                if (!preventChange2) controller.set_lens_param(param, value);
            }
            function setInitialValue(v: real): void {
                preventChange2 = true;
                value = v;
                preventChange2 = false;
            }
        }

        Label {
            text: qsTr("Pixel focal length");

            Row {
                spacing: 4 * dpiScale;
                width: parent.width;
                SmallNumberField { id: fx; param: "fx"; }
                SmallNumberField { id: fy; param: "fy"; }
            }
        }
        Label {
            text: qsTr("Focal center");

            Row {
                spacing: 4 * dpiScale;
                width: parent.width;
                SmallNumberField { id: cx; param: "cx"; }
                SmallNumberField { id: cy; param: "cy"; }
            }
        }
        Label {
            text: qsTr("Distortion coefficients");

            Column {
                spacing: 4 * dpiScale;
                width: parent.width;
                Row {
                    spacing: 4 * dpiScale;
                    width: parent.width;
                    SmallNumberField { id: k1; param: "k1"; precision: 16; }
                    SmallNumberField { id: k2; param: "k2"; precision: 16; }
                }
                Row {
                    spacing: 4 * dpiScale;
                    width: parent.width;
                    SmallNumberField { id: k3; param: "k3"; precision: 16; }
                    SmallNumberField { id: k4; param: "k4"; precision: 16; }
                }
            }
        }
        Row {
            anchors.horizontalCenter: parent.horizontalCenter;
            spacing: 5 * dpiScale;
            LinkButton {
                text: qsTr("Export STMap");
                OutputPathField { id: opf; visible: false; }
                enabled: window.videoArea.vid.loaded;
                onClicked: {
                    opf.selectFolder("", function(folder_url) {
                        if (controller.has_per_frame_lens_data()) {
                            messageBox(Modal.Question, qsTr("This file contains per-frame lens metadata. Do you want to export an STMap sequence or a single frame?"), [
                                { text: qsTr("Single frame"), accent: true, clicked: () => { controller.export_stmap(folder_url, false); } },
                                { text: qsTr("STMap sequence"), clicked: () => { controller.export_stmap(folder_url, true); } },
                            ]);
                        } else {
                            controller.export_stmap(folder_url, false);
                        }
                    });
                }

                Connections {
                    target: controller;
                    function onStmap_progress(progress: real, ready: int, total: int): void {
                        window.videoArea.videoLoader.active = progress < 1;
                        window.videoArea.videoLoader.currentFrame = ready;
                        window.videoArea.videoLoader.totalFrames = total;
                        window.videoArea.videoLoader.text = progress < 1? qsTr("Exporting %1...") : "";
                        window.videoArea.videoLoader.progress = progress < 1? progress : -1;
                        window.videoArea.videoLoader.cancelable = true;
                    }
                }
            }
            LinkButton {
                text: qsTr("Clear");
                visible: controller.lens_loaded;
                onClicked: controller.clear_lens_profile();
            }
        }
    }

    DropTarget {
        parent: root.innerItem;
        color: styleBackground2;
        z: 999;
        anchors.rightMargin: -28 * dpiScale;
        anchors.topMargin: 35 * dpiScale;
        anchors.bottomMargin: -35 * dpiScale;
        extensions: fileDialog.extensions;
        onLoadFile: (url) => root.loadFile(url);
    }

    // -------------------------------------------------------------------
    // ---------------------- Maintenance functions ----------------------
    // -------------------------------------------------------------------
    /*
    property int fileno: 0;
    property var files: [
        ... // dir /b | clip
    ];
    Shortcut {
        sequences: ["F8"];
        onActivated: {
            root.fileno = Math.abs(++fileno % files.length);
            console.log(root.fileno);
            controller.load_lens_profile("file:///d:/lens_review/" + root.files[root.fileno]);
        }
    }
    Shortcut {
        sequences: ["F7"];
        onActivated: {
            root.fileno = Math.abs(--fileno % files.length);
            console.log(root.fileno);
            controller.load_lens_profile("file:///d:/lens_review/" + root.files[root.fileno]);
        }
    }
    Shortcut {
        sequences: ["Delete"];
        onActivated: {
            console.log("deleting " + root.files[root.fileno]);
            filesystem.move_to_trash("file:///d:/lens_review/" + root.files[root.fileno]);
        }
    }
    */
}
