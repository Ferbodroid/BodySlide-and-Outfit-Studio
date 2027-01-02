/*
BodySlide and Outfit Studio
See the included LICENSE file
*/

#include "AdaptiveShrinkwrapDialog.h"
#include "OutfitStudioFrame.h"
#include "ShapeTreeItems.h"
#include "project/ProjectOperations.h"
#include "utils/ProjectUtil.h"

#include <cmath>
#include <numeric>
#include <wx/artprov.h>
#include <wx/display.h>
#include <wx/file.h>
#include <wx/generic/statbmpg.h>

namespace AdaptiveShrinkwrap {

wxBoxSizer* ShrinkwrapDialog::Row(const wxString& label) {
	auto row = new wxBoxSizer(wxHORIZONTAL);
	controls->Add(row, 0, wxEXPAND | wxLEFT | wxRIGHT, 5);
	if (!label.empty())
		row->Add(new wxStaticText(panel, wxID_ANY, label), 0, wxALIGN_CENTER_VERTICAL | wxALL, 4);
	return row;
}
wxChoice* ShrinkwrapDialog::Choice(const wxString& label, const wxArrayString& items, int initial) {
	auto choice = new wxChoice(panel, wxID_ANY, wxDefaultPosition, wxDefaultSize, items);
	choice->SetSelection(initial);
	choice->SetMinSize(FromDIP(wxSize(135, -1)));
	Row(label)->Add(choice, 1, wxALL, 2);
	return choice;
}
wxSpinCtrlDouble* ShrinkwrapDialog::Number(wxBoxSizer* row, double value, double min, double max, double step) {
	auto spin = new Spin(panel, wxID_ANY, wxEmptyString, wxDefaultPosition, FromDIP(wxSize(90, -1)), wxSP_ARROW_KEYS, min, max, value, step);
	spin->SetDigits(step == 1 ? 0 : 4);
	spin->SetValue(value);
	row->Add(spin, 1, wxALL, 2);
	return spin;
}
wxCheckBox* ShrinkwrapDialog::Check(const wxString& label, bool on) {
	auto check = new wxCheckBox(panel, wxID_ANY, label);
	check->SetValue(on);
	Row({})->Add(check, 0, wxALL, 4);
	return check;
}

ShrinkwrapDialog::ShrinkwrapDialog(wxWindow* parent,
								   wxGLPanel& source,
								   const std::vector<Mesh*>& meshes,
								   ProjectionBatch& snapshots,
								   Mesh* base,
								   OutfitProject& owner,
								   const UndoStateProject& state)
	: wxDialog(parent, wxID_ANY, _("Shrinkwrap"), wxDefaultPosition, wxDefaultSize, wxDEFAULT_DIALOG_STYLE | wxRESIZE_BORDER)
	, editorView(source)
	, batch(snapshots)
	, project(owner)
	, edit(state)
	, sourceMesh(*meshes.front())
	, faces(batch.Source(0).faces) {
	auto title = meshes.size() == 1 ? wxString::FromUTF8(meshes.front()->shapeName) : wxString::Format(_("%zu shapes"), meshes.size());
	SetTitle(GetTitle() + " - " + title);
	auto main = new wxBoxSizer(wxHORIZONTAL);
	auto left = new wxBoxSizer(wxVERTICAL);
	main->Add(left, 1, wxEXPAND | wxALL, 5);
	canvas = new wxGLCanvas(this, GLSurface::GetGLAttribs());
	context = std::make_unique<wxGLContext>(canvas, nullptr, &GLSurface::GetGLContextAttribs());
	left->Add(canvas, 1, wxEXPAND);
	canvas->SetMinSize(wxSize(1, 1));
	selectionLabel = new wxStaticText(this, wxID_ANY, _("Selected: 0"));
	message = new wxStaticText(this, wxID_ANY, "", wxDefaultPosition, wxDefaultSize, wxST_ELLIPSIZE_END);
	message->SetMinSize(wxSize(1, -1));
	left->Add(message, 0, wxEXPAND | wxALL, 3);
	auto buttons = new wxBoxSizer(wxHORIZONTAL);
	auto fit = new wxButton(this, wxID_ANY, _("Frame target"));
	buttons->Add(fit);
	const wxSize iconSize(16, 16);
	auto helpIcon = wxBitmapBundle::FromSVGFile(wxString::FromUTF8(Config["AppDir"]) + "/res/images/ShrinkwrapHelp.svg", iconSize);
	if (!helpIcon.IsOk())
		helpIcon = wxArtProvider::GetBitmapBundle(wxART_QUESTION, wxART_BUTTON, iconSize);
	auto help = new wxBitmapButton(this, wxID_HELP, helpIcon);
	help->SetName(_("Shrinkwrap help"));
	help->SetToolTip(_("Shrinkwrap help (F1)"));
	help->Bind(wxEVT_BUTTON, [this](wxCommandEvent&) { ShowHelp(); });
	buttons->Add(help, 0, wxLEFT | wxEXPAND, 4);
	buttons->Add(selectionLabel, 1, wxALIGN_CENTER_VERTICAL | wxLEFT, 6);
	apply = new wxButton(this, wxID_APPLY, _("Apply"));
	apply->Disable();
	buttons->Add(apply);
	auto cancel = new wxButton(this, wxID_CANCEL, _("Cancel"));
	buttons->Add(cancel);
	SetEscapeId(wxID_NONE);
	cancel->Bind(wxEVT_BUTTON, [this](wxCommandEvent&) { EndModal(wxID_CANCEL); });
	Bind(wxEVT_CLOSE_WINDOW, [this](wxCloseEvent&) { EndModal(wxID_CANCEL); });
	left->Add(buttons, 0, wxEXPAND);
	panel = new wxScrolledWindow(this, wxID_ANY, wxDefaultPosition, wxDefaultSize, wxVSCROLL | wxHSCROLL);
	panel->SetScrollRate(FromDIP(15), FromDIP(15));
	controls = new wxBoxSizer(wxVERTICAL);
	panel->SetSizer(controls);
	main->Add(panel, 0, wxEXPAND | wxALL, 5);
	auto& mesh = *meshes.front();
	const auto& original = batch.Source(0);
	wxArrayString choices;
	choices.Add(_("(None)"));
	int initial = 0;
	for (auto m : source.gls.GetMeshesFiltered()) {
		if (std::find(meshes.begin(), meshes.end(), m) != meshes.end() || m->nTris <= 0)
			continue;
		names.push_back(m->shapeName);
		choices.Add(wxString::FromUTF8(m->shapeName));
		if (m == base)
			initial = int(names.size());
	}
	tool = Choice(_("Mode"), {_("Projection"), _("Attachments"), _("Lattice"), _("Section path")});
	tool->GetContainingSizer()->ShowItems(meshes.size() == 1);
	body = Choice(_("Surface"), choices, names.size() == 1 ? 1 : initial);
	showSurface = Check(_("Show surface"), false);
	transparent = new wxCheckBox(panel, wxID_ANY, _("50% opacity"));
	showSurface->GetContainingSizer()->Add(transparent, 0, wxALL, 4);
	transparent->SetToolTip(_("Show the projection surface at half opacity."));
	wireframe = Check(_("Wireframe"), false);
	wireframe->SetToolTip(_("Show edges over the target faces (W)."));
	projectionDirection = Choice(_("Direction"), {_("Nearest surface"), _("Model XYZ"), _("Source normal"), _("Reference normal")});
	direction = Choice(_("Direction"), {_("Off"), _("Model XYZ"), _("Cage UVW"), _("Source normal"), _("Reference normal"), _("Nearest surface")});
	direction->GetContainingSizer()->ShowItems(false);
	vectorRow = Row(_("Vector"));
	for (int k = 0; k < 3; ++k)
		axis[k] = Number(vectorRow, k == 2 ? -1 : 0, -10000, 10000);
	cast = Choice(_("Cast"), {_("Positive"), _("Negative"), _("Both")}, 2);
	vectorRow->ShowItems(false);
	castRow = cast->GetContainingSizer();
	castRow->ShowItems(false);
	side = Choice(_("Faces"), {_("Both"), _("Front"), _("Back")});
	distance = Number(Row(_("Max distance")), 10, .0001, 100000);
	offset = Number(Row(_("Offset")), 0, -100000, 100000, .01);
	projectionInfluence = Number(Row(_("Influence")), 1, 0, 1, .05);
	projectionInfluence->SetToolTip(_("Blend with the original shape. Full projection can flatten thick details."));
	preserve = Check(_("Preserve Shape"), true);
	preserve->SetToolTip(_("Keep each group rigid. A fully masked vertex protects the whole group."));
	auto root = controls;
	groupControls = controls = new wxBoxSizer(wxVERTICAL);
	root->Add(controls, 0, wxEXPAND);
	auto presets = Row({});
	Button(presets, _("Load preset..."), [this] { LoadPreset(); });
	Button(presets, _("Save preset..."), [this] { SavePreset(); });
	group = Choice(_("Vertex group"), {_("(New)")});
	group->SetToolTip(_("Click a group in the preview to select it. Alt-click cycles overlapping groups."));
	pickVertices = Check(_("Select vertices"), false);
	pickVertices->SetToolTip(_("Select on the original mesh. Turn off to preview the fit."));
	pickControls = controls = new wxBoxSizer(wxVERTICAL);
	groupControls->Add(controls, 0, wxEXPAND);
	auto pickRow = Row({});
	Button(pickRow, _("Select linked"), [this] {
		vertices = pattern->Linked(vertices);
		VertexSelectionChanged();
		Draw();
	});
	Button(pickRow, _("Clear selection"), [this] {
		group->SetSelection(0);
		ChooseGroup();
		Draw();
	});
	pickRow = Row({});
	Button(pickRow, _("Add group"), [this] { AddGroup(false); });
	Button(pickRow, _("Repeat"), [this] { AddGroup(true); })->SetToolTip(_("Select one complete row or one linked piece to find matching groups."));
	controls = groupControls;
	auto actions = Row({});
	removeGroup = Button(actions, _("Remove group"), [this] {
		int i = group->GetSelection();
		if (i > 0) {
			groups.erase(groups.begin() + i - 1);
			RefreshGroups(0);
		}
	});
	removeGroup->Disable();
	Button(actions, _("Clear groups"), [this] {
		groups.clear();
		RefreshGroups(0);
	});
	groupControls->ShowItems(false);
	controls = root;
	for (int i = 0; i < mesh.nVerts; ++i)
		if (mesh.mask && mesh.mask[i] > 0)
			masked.push_back(i);
	const auto fittedGrid = FitGrid(original.vertices);
	useMask = Check(_("Respect vertex mask"), true);
	useMask->SetToolTip(_("Protect masked vertices during lattice and attachment edits."));
	includeAttachments = Check(_("Use attachments"), true);
	latticeControls = controls = new wxBoxSizer(wxVERTICAL);
	root->Add(controls, 0, wxEXPAND);
	showCage = Check(_("Show cage"), true);
	operation = Choice(_("Transform"), {_("Move"), _("Rotate"), _("Scale")});
	localAxes = Check(_("Use lattice axes"), true);
	const wxArrayString axes{_("U"), _("V"), _("W")};
	auto legend = Row(_("Local axes"));
	for (int k = 0; k < 3; ++k) {
		auto label = new wxStaticText(panel, wxID_ANY, axes[k]);
		label->SetForegroundColour(wxColour(k == 0 ? 255 : 85, k == 1 ? 210 : 90, k == 2 ? 255 : 80));
		label->SetFont(label->GetFont().Bold());
		legend->Add(label, 1, wxALIGN_CENTER_VERTICAL | wxALL, 4);
	}
	layer = Choice(_("Layer axis"), axes);
	layer->SetToolTip(_("Select layer uses the last selected point and this axis."));
	auto row = Row({});
	Button(row, _("Select all"), [this] { SelectAll(Selection::Replace); });
	Button(row, _("Select layer"), [this] { SelectLayer(); });
	Button(row, _("Clear selection"), [this] {
		selected.clear();
		Draw();
	});
	row = Row({});
	Button(row, _("Undo edit"), [this] {
		if (history.Step(session.cage, false))
			PreviewResult();
	});
	Button(row, _("Redo edit"), [this] {
		if (history.Step(session.cage, true))
			PreviewResult();
	});
	Button(row, _("Reset edits"), [this] {
		auto old = session.cage.Controls();
		session.cage.ResetEdits();
		history.Record(old, session.cage.Controls());
		PreviewResult();
	});
	strength = Number(Row(_("Strength")), 1, 0, 1, .05);

	gridSettings = Check(_("Cage settings"), false);
	gridControls = controls = new wxBoxSizer(wxVERTICAL);
	latticeControls->Add(controls, 0, wxEXPAND);
	auto position = Row(_("Center XYZ"));
	auto rotation = Row(_("Degrees XYZ"));

	auto dimensions = Row(_("Size UVW"));
	auto counts = Row(_("Count UVW"));
	int longest = 0, shortest = 0;
	for (int k = 0; k < 3; k++) {
		center[k] = Number(position, fittedGrid.center[k], -100000, 100000);
		angles[k] = Number(rotation, 0, -360, 360, 1);
		size[k] = Number(dimensions, fittedGrid.dimensions[k], .0001, 100000);
		resolution[k] = Number(counts, 3, 2, 16, 1);
		if (size[k]->GetValue() > size[longest]->GetValue())
			longest = k;
		if (size[k]->GetValue() < size[shortest]->GetValue())
			shortest = k;
	}
	falloff = Number(Row(_("Exterior falloff")), 1, .0001, 100000);
	Button(Row({}), _("Rebuild cage (reset edits)"), [this] { Place(session.cage.Rest()); });
	attachmentControls = controls = new wxBoxSizer(wxVERTICAL);
	root->Add(controls, 0, wxEXPAND);
	Heading(_("Attachments"));
	region = Choice(_("Attachment"), {_("(New)")});
	reference = Choice(_("Attach to"), choices, body->GetSelection());
	reference->SetToolTip(_("Changes the selected attachment. Choose (New) to set another reference before adding."));
	showReference = Check(_("Show attachment reference"), true);
	behavior = Choice(_("Behavior"), {_("Follow"), _("Snap"), _("Rigid")}, state.sliderName.empty() ? 1 : 0);
	behavior->SetToolTip(_("Snap moves vertices onto the reference. Follow and Rigid transfer its active slider movement or pin the region during cage edits."));
	influence = Number(Row(_("Influence")), 1, 0, 1, .05);
	reach = Number(Row(_("Bind distance")), 10, .0001, 100000);
	reach->SetToolTip(_("Maximum search distance when binding. Increasing it keeps the same nearest hit."));
	Heading(_("Add attachment"));
	row = Row({});
	addSelected = Button(row, _("Selected vertices"), [this] { BindRegions(BindAction::Selected); });
	addRemaining = Button(row, _("Remaining groups"), [this] { BindRegions(BindAction::Remaining); });
	addRemaining->SetToolTip(_("Create a new attachment for unassigned groups. With an attachment selected, use the projection surface."));
	row = Row({});
	Button(row, _("Unmasked vertices"), [this] { BindRegions(BindAction::Unmasked); });
	addMasked = Button(row, _("Masked vertices"), [this] { BindRegions(BindAction::Masked); });
	addCage = Button(Row({}), _("Selected cage points"), [this] { BindRegions(BindAction::Cage); });
	addSections = Row({});
	Button(addSections, _("First section"), [this] { BindRegions(BindAction::First); });
	Button(addSections, _("Last section"), [this] { BindRegions(BindAction::Last); });
	row = Row({});
	detachGroup = Button(row, _("Detach group"), [this] { DetachGroup(); });
	detachGroup->SetToolTip(_("Remove the selected vertex group from this attachment. Keep the group and its shape."));
	rebind = Button(row, _("Rebind all"), [this] { BindRegions(BindAction::Rebind); });
	rebind->SetToolTip(_("Recalculate each attachment on its own reference. The preview may stay the same."));
	removeRegion = Button(row, _("Remove attachment"), [this] {
		int i = region->GetSelection();
		if (i > 0) {
			session.regions.erase(session.regions.begin() + i - 1);
			RefreshRegions(0);
			PreviewResult();
		}
	});
	showRegions = Check(_("Highlight attachment"), true);
	sectionControls = controls = new wxBoxSizer(wxVERTICAL);
	root->Add(controls, 0, wxEXPAND);
	along = Choice(_("Length axis"), axes, longest);
	contact = Choice(_("Contact side"), {_("-U"), _("+U"), _("-V"), _("+V"), _("-W"), _("+W")}, 2 * (shortest == longest ? (longest + 1) % 3 : shortest));
	rows = Number(Row(_("Cross-sections")), 8, 2, 2048, 1);
	showSections = Check(_("Show sections"), true);
	showSections->SetToolTip(_("Green crossbars, yellow contact path. White marks the start and pink the end."));
	along->SetToolTip(_("Cage axis from the first section to the last."));
	contact->SetToolTip(_("Choose the cage direction facing the surface. The yellow arrow shows this side."));
	controls = root;
	latticeControls->ShowItems(false);
	attachmentControls->ShowItems(false);
	sectionControls->ShowItems(false);
	includeAttachments->Hide();
	useMask->Hide();
	selectionLabel->Hide();
	SetSizer(main);
	// Match Slider Transfer's monitor and viewport in screen coordinates.
	wxRect viewport = source.GetScreenRect();
	viewport.Intersect(wxDisplay(&source).GetClientArea());
	auto resizePanel = [this, buttons] {
		int width = GetClientSize().x;
		int available = width - buttons->GetMinSize().x - 20;
		panel->SetMinSize(wxSize(std::max(1, std::min({FromDIP(410), width / 2, available})), 1));
	};
	Bind(wxEVT_SIZE, [resizePanel](wxSizeEvent& e) {
		resizePanel();
		e.Skip();
	});
	// Clamp the control pane on small displays and retain horizontal scrolling.
	SetSize(viewport);
	resizePanel();
	Layout();
	panel->FitInside();

	canvas->Bind(wxEVT_PAINT, &ShrinkwrapDialog::Paint, this);
	canvas->Bind(wxEVT_SIZE, [this](wxSizeEvent& e) {
		if (target && e.GetSize().x > 0 && e.GetSize().y > 0) {
			if (fitted && !dragging)
				Frame();
			else
				view.SetSize(e.GetSize().x, e.GetSize().y);
			canvas->Refresh(false);
		}
		e.Skip();
	});
	canvas->Bind(wxEVT_LEFT_DOWN, &ShrinkwrapDialog::Down, this);
	canvas->Bind(wxEVT_LEFT_DCLICK, &ShrinkwrapDialog::Down, this);
	canvas->Bind(wxEVT_LEAVE_WINDOW, [this](wxMouseEvent&) {
		if (hover >= 0 && !dragging) {
			hover = -1;
			Draw();
		}
	});
	canvas->Bind(wxEVT_MOTION, &ShrinkwrapDialog::Motion, this);
	canvas->Bind(wxEVT_LEFT_UP, [this](wxMouseEvent& e) {
		if (selecting) {
			last = e.GetPosition();
			boxing |= std::max(std::abs(last.x - anchor.x), std::abs(last.y - anchor.y)) >= FromDIP(4);
			EndSelection(false);
		}
		else
			Finish(false);
	});
	canvas->Bind(wxEVT_MOUSE_CAPTURE_LOST, [this](wxMouseCaptureLostEvent&) {
		navigation = wxMOUSE_BTN_NONE;
		EndSelection(true);
		Finish(true);
	});
	canvas->Bind(wxEVT_MOUSEWHEEL, [this](wxMouseEvent& e) {
		if (target && !dragging && !selecting) {
			fitted = false;
			ZoomTarget(view, e.GetWheelRotation(), e.ShiftDown());
			hover = -1;
			Draw();
		}
	});
	for (auto event : {wxEVT_MIDDLE_DOWN, wxEVT_RIGHT_DOWN})
		canvas->Bind(event, [this](wxMouseEvent& e) {
			if (!target || dragging || selecting || navigation != wxMOUSE_BTN_NONE)
				return;
			canvas->SetFocus();
			last = e.GetPosition();
			navigation = e.GetButton();
			canvas->CaptureMouse();
		});
	for (auto event : {wxEVT_MIDDLE_UP, wxEVT_RIGHT_UP})
		canvas->Bind(event, [this](wxMouseEvent& e) {
			if (navigation == e.GetButton())
				NavigationEnd();
		});
	Bind(wxEVT_CHAR_HOOK, &ShrinkwrapDialog::Key, this);
	// wx suppresses CHAR_HOOK during capture. The focused canvas still gets KEY_DOWN.
	canvas->Bind(wxEVT_KEY_DOWN, [this](wxKeyEvent& e) {
		if (canvas->HasCapture() && e.GetKeyCode() == WXK_ESCAPE)
			Key(e);
		else
			e.Skip();
	});
	fit->Bind(wxEVT_BUTTON, [this](wxCommandEvent&) {
		if (target && !dragging && !selecting) {
			Frame();
			Draw();
		}
	});
	apply->Bind(wxEVT_BUTTON, [this](wxCommandEvent&) {
		if (!dragging && !selecting && apply->IsEnabled())
			EndModal(wxID_OK);
	});
	panel->Bind(wxEVT_CHOICE, [this](wxCommandEvent& e) {
		auto source = e.GetEventObject();
		if (source == group || source == region) {
			if (source == group)
				ChooseGroup();
			else
				InspectRegion();
			return ShowSelection();
		}
		if (source == tool) {
			pickVertices->SetValue(false);
			panel->Scroll(0, 0);
			return ConfigureMode();
		}
		if (source == along || source == contact) {
			emphasis = source == along ? 1 : 2;
			if (contact->GetSelection() / 2 == along->GetSelection()) {
				int other = (along->GetSelection() + 1) % 3;
				if (source == along)
					contact->SetSelection(2 * other + contact->GetSelection() % 2);
				else
					along->SetSelection(other);
			}
			Slice();
			return;
		}
		if (source == layer)
			emphasis = 0;
		if (source == operation || source == layer) {
			Draw();
			return;
		}
		if ((source == reference || source == behavior) && region->GetSelection() > 0)
			return BindRegions(BindAction::Update);
		if (source == body && session.regions.empty())
			reference->SetSelection(body->GetSelection());
		PreviewResult();
	});
	auto updateCount = [this](wxCommandEvent&) {
		if (!editing && (!validSections || int(rows->GetValue()) != int(session.sections.size())))
			Slice();
	};
	rows->Bind(wxEVT_TEXT, updateCount);
	rows->Bind(wxEVT_SPINCTRLDOUBLE, updateCount);
	panel->Bind(wxEVT_CHECKBOX, [this](wxCommandEvent& e) {
		auto source = e.GetEventObject();
		if (source == preserve)
			pickVertices->SetValue(false);
		if (source == preserve || source == pickVertices || source == gridSettings)
			return ConfigureMode();
		if (source == showSurface || source == transparent || source == showReference)
			return ShowSelection();
		if (source == showCage) {
			SetBoxTool(false);
			hover = -1;
			return Draw();
		}
		if (source != includeAttachments && source != useMask)
			return Draw();
		PreviewResult();
	});
	for (auto field : {strength, influence, projectionInfluence, distance, offset, axis[0], axis[1], axis[2]}) {
		auto update = [this](wxCommandEvent&) { PreviewResult(); };
		field->Bind(wxEVT_TEXT, update);
		field->Bind(wxEVT_SPINCTRLDOUBLE, update);
	}
	ConfigureMode();
}

void ShrinkwrapDialog::SavePreset() {
	int id = body->GetSelection();
	if (id <= 0) {
		wxMessageBox(_("Choose a projection surface first."), GetTitle(), wxOK, this);
		return;
	}
	wxFileDialog file(this, _("Save Shrinkwrap preset"), wxString::FromUTF8(ProjectUtil::GetToolPresetPath()), "", _("Shrinkwrap presets (*.json)|*.json"), wxFD_SAVE | wxFD_OVERWRITE_PROMPT);
	if (file.ShowModal() != wxID_OK)
		return;
	ShrinkwrapPreset preset;
	preset.surface = names[id - 1];
	preset.distance = distance->GetValue();
	preset.offset = offset->GetValue();
	preset.groups = groups;
	preset.useAttachments = includeAttachments->IsChecked();
	for (const auto& r : session.regions)
		preset.attachments.push_back(r);
	std::string data;
	try {
		data = preset.Encode(sourceMesh.shapeName, batch.Source(0));
	}
	catch (const std::exception&) {
		wxMessageBox(_("Cannot encode the preset."), GetTitle(), wxOK, this);
		return;
	}
	wxTempFile out(file.GetPath());
	if (data.size() > ShrinkwrapPreset::MaxFileSize || !out.IsOpened() || !out.Write(data.data(), data.size()) || !out.Commit())
		wxMessageBox(_("Cannot save the preset."), GetTitle(), wxOK, this);
}

void ShrinkwrapDialog::LoadPreset() {
	wxFileDialog file(this, _("Load Shrinkwrap preset"), wxString::FromUTF8(ProjectUtil::GetToolPresetPath()), "", _("Shrinkwrap presets (*.json)|*.json"), wxFD_OPEN | wxFD_FILE_MUST_EXIST);
	if (file.ShowModal() != wxID_OK)
		return;
	wxFile input(file.GetPath());
	auto size = input.IsOpened() ? input.Length() : -1;
	if (size <= 0 || size > wxFileOffset(ShrinkwrapPreset::MaxFileSize)) {
		wxMessageBox(_("Cannot read the preset."), GetTitle(), wxOK, this);
		return;
	}
	std::string data(size_t(size), 0);
	if (input.Read(data.data(), data.size()) != size) {
		wxMessageBox(_("Incomplete preset file."), GetTitle(), wxOK, this);
		return;
	}
	auto preset = ShrinkwrapPreset::Decode(data, sourceMesh.shapeName, batch.Source(0));
	if (!preset) {
		wxMessageBox(_("Invalid preset or different target shape or topology."), GetTitle(), wxOK, this);
		return;
	}
	int id = ReferenceIndex(preset->surface);
	ProjectionSurface next;
	auto mesh = id ? editorView.GetMesh(preset->surface) : nullptr;
	if (!mesh || !next.Reset(ReadReference(*mesh, id))) {
		wxMessageBox(_("Missing or invalid surface: ") + wxString::FromUTF8(preset->surface), GetTitle(), wxOK, this);
		return;
	}
	Session staged;
	if (!BindSet(preset->attachments, staged.regions)) {
		wxMessageBox(_("Cannot bind the preset. Check the reference shapes and bind distances."), GetTitle(), wxOK, this);
		return;
	}
	PathOptions options;
	options.direction = Direction::Nearest;
	options.ray.maxDistance = preset->distance;
	options.offset = preset->offset;
	bool attach = preset->useAttachments && !staged.regions.empty();
	auto status = !preset->groups.empty() || attach ? batch.ProjectGroups(next, options, preset->groups, staged, {}, attach)
												  : batch.Project(next, options, 1, true);
	if (!status) {
		wxMessageBox(_("Cannot project the preset in this pose. Settings unchanged."), GetTitle(), wxOK, this);
		return;
	}
	editing = true;
	projection = std::move(next);
	prepared = id;
	body->SetSelection(id);
	reference->SetSelection(id);
	distance->SetValue(preset->distance);
	offset->SetValue(preset->offset);
	includeAttachments->SetValue(preset->useAttachments);
	session.regions.swap(staged.regions);
	groups.swap(preset->groups);
	editing = false;
	RefreshRegions(0);
	RefreshGroups(0);
}

void ShrinkwrapDialog::VertexSelectionChanged() {
	group->SetSelection(0);
	removeGroup->Disable();
	region->SetSelection(0);
	UpdateRegion();
}

void ShrinkwrapDialog::ChooseGroup() {
	int index = group->GetSelection();
	vertices.clear();
	int match = 0;
	if (index > 0) {
		const auto& members = groups[index - 1];
		for (auto i : members)
			if (pattern->Primary(i))
				vertices.push_back(i);
		for (size_t i = 0; i < session.regions.size(); ++i) {
			if (GroupAttached(members, session.regions[i].indices)) {
				match = int(i + 1);
				break;
			}
		}
	}
	region->SetSelection(match);
	removeGroup->Enable(index > 0);
	InspectRegion();
}

void ShrinkwrapDialog::RefreshGroups(int active) {
	hover = -1;
	group->Clear();
	group->Append(_("(New)"));
	for (size_t i = 0; i < groups.size(); ++i) {
		size_t count = std::count_if(groups[i].begin(), groups[i].end(), [&](auto j) { return pattern->Primary(j); });
		group->Append(wxString::Format(_("Group %zu (%zu)"), i + 1, count));
	}
	group->SetSelection(active);
	ChooseGroup();
	pickVertices->SetValue(false);
	ConfigureMode();
}

void ShrinkwrapDialog::AddGroup(bool repeat) {
	size_t start = groups.size();
	if (!pattern->Add(batch.Source(0), vertices, repeat, groups)) {
		ErrorText(_("Select at least two vertices outside existing groups."));
		return;
	}
	RefreshGroups(int(start + 1));
}

void ShrinkwrapDialog::ConfigureMode() {
	if (GroupMode() && !pattern)
		pattern.emplace(batch.Source(0));
	groupControls->ShowItems(GroupMode());
	pickControls->ShowItems(Picking());
	bool sections = ModeSelected() == ToolMode::Sections;
	bool keep = Direct() && preserve->IsChecked();
	projectionDirection->GetContainingSizer()->ShowItems(Direct() && !keep);
	projectionInfluence->GetContainingSizer()->ShowItems(Direct() && !keep);
	preserve->Show(Direct());
	direction->GetContainingSizer()->ShowItems(sections);
	side->GetContainingSizer()->ShowItems((Direct() && !keep) || sections);
	distance->GetContainingSizer()->ShowItems(Direct() || sections);
	offset->GetContainingSizer()->ShowItems(Direct() || sections);
	latticeControls->ShowItems(CageMode());
	gridControls->ShowItems(CageMode() && gridSettings->IsChecked());
	attachmentControls->ShowItems(AttachmentControls());
	sectionControls->ShowItems(sections);
	useMask->Show(!Direct() && !masked.empty());
	selectionLabel->Show(CageMode() || GroupMode());
	SetBoxTool(false);
	if (Picking() || CageMode())
		canvas->SetFocus();
	if (target)
		view.ClearOverlays();
	handleType = hover = -1;
	UpdateRegion();
	Layout();
	if (!Direct() && session.cage.Rest().empty())
		return Place(batch.Source(0).vertices);
	PreviewResult();
}

void ShrinkwrapDialog::UpdateRegion() {
	int active = region->GetSelection();
	int index = group->GetSelection();
	bool visible = AttachmentControls();
	bool attached = active > 0 && index > 0 && GroupAttached(groups[index - 1], session.regions[active - 1].indices);
	addSelected->GetContainingSizer()->ShowItems(visible && (GroupMode() || !groups.empty() || !vertices.empty()));
	addSelected->Enable(!vertices.empty() && !attached);
	addRemaining->Enable(!groups.empty() && !RemainingGroups(groups, session.regions, batch.Source(0).vertices.size()).empty());
	addMasked->Enable(!masked.empty());
	addCage->Show(visible && (CageMode() || !selected.empty()));
	addCage->Enable(!selected.empty());
	addSections->ShowItems(visible && (ModeSelected() == ToolMode::Sections || (ModeSelected() == ToolMode::Attachments && validSections)));
	detachGroup->Show(GroupMode());
	detachGroup->Enable(attached);
	removeRegion->Enable(active > 0);
	rebind->Enable(!session.regions.empty());
	includeAttachments->Show((ModeSelected() == ToolMode::Lattice || GroupMode()) && !session.regions.empty());
	panel->Layout();
	panel->FitInside();
}

void ShrinkwrapDialog::ShowHelp() {
	if (!helpWindow) {
		// Use the dialog's effective appearance, including System mode.
		const bool dark = GetBackgroundColour().GetLuminance() < 0.5;
		const wxString dir = wxString::FromUTF8(Config["AppDir"].c_str()) + "/res/help/";
		wxBitmap guide(dir + (dark ? "Shrinkwrap-dark.png" : "Shrinkwrap-light.png"), wxBITMAP_TYPE_PNG);
		if (!guide.IsOk()) {
			wxMessageBox(_("Could not load the Shrinkwrap guide."), GetTitle(), wxOK | wxICON_ERROR, this);
			return;
		}

		helpWindow = new wxDialog(this, wxID_ANY, _("Shrinkwrap help"), wxDefaultPosition, wxDefaultSize,
								  wxDEFAULT_DIALOG_STYLE | wxRESIZE_BORDER | wxMAXIMIZE_BOX);
		auto page = new wxScrolledWindow(helpWindow);
		page->SetMinSize(wxSize(1, 1));
		auto windowLayout = new wxBoxSizer(wxVERTICAL);
		windowLayout->Add(page, 1, wxEXPAND);
		helpWindow->SetSizer(windowLayout);
		page->SetScrollRate(FromDIP(20), FromDIP(20));
		auto image = new wxGenericStaticBitmap(page, wxID_ANY, guide);
		image->SetScaleMode(wxStaticBitmap::Scale_AspectFit);
		image->SetMinSize(FromDIP(wxSize(1080, 840)));
		auto layout = new wxBoxSizer(wxVERTICAL);
		layout->Add(image, 1, wxEXPAND);
		page->SetSizer(layout);

		helpWindow->SetClientSize(FromDIP(wxSize(1296, 1008)));
		wxSize size = helpWindow->GetSize();
		size.DecTo(wxDisplay(this).GetClientArea().GetSize());
		helpWindow->SetSize(size);
		helpWindow->CentreOnParent();
		helpWindow->Bind(wxEVT_CLOSE_WINDOW, [this](wxCloseEvent&) {
			helpWindow->Hide();
			canvas->SetFocus();
		});
		helpWindow->Bind(wxEVT_CHAR_HOOK, [this](wxKeyEvent& e) {
			if (e.GetKeyCode() == WXK_ESCAPE)
				helpWindow->Close();
			else
				e.DoAllowNextEvent();
		});
	}
	helpWindow->Show();
	helpWindow->Raise();
}

void ShrinkwrapDialog::Place(const Points& rest) {
	Grid grid;
	for (int k = 0; k < 3; k++) {
		grid.center[k] = center[k]->GetValue();
		grid.dimensions[k] = size[k]->GetValue();
		grid.count[k] = int(resolution[k]->GetValue());
	}
	grid.SetRotationDegrees({float(angles[0]->GetValue()), float(angles[1]->GetValue()), float(angles[2]->GetValue())});
	grid.falloff = falloff->GetValue();
	if (!session.Place(grid, rest))
		return ErrorText(_("Invalid cage or target geometry."));
	history = {};
	selected.clear();
	hover = -1;
	if (target)
		view.ClearOverlays();
	handleType = -1;
	Slice(true);
	if (target && fitted) {
		Frame();
		Draw();
	}
}
void ShrinkwrapDialog::SelectLayer() {
	if (selected.empty())
		return;
	int k = layer->GetSelection();
	auto index = [&](size_t i) { return ControlUVW(i, session.grid)[k]; };
	auto active = index(selected.back());
	selected.clear();
	for (size_t i = 0; i < session.cage.Controls().size(); ++i)
		if (index(i) == active)
			selected.push_back(i);
	Draw();
}

int ShrinkwrapDialog::ReferenceIndex(const std::string& name) const {
	auto it = std::find(names.begin(), names.end(), name);
	return it == names.end() ? 0 : int(it - names.begin()) + 1;
}

void ShrinkwrapDialog::RefreshRegions(int active) {
	region->Clear();
	region->Append(_("(New)"));
	for (size_t i = 0; i < session.regions.size(); ++i) {
		const auto& r = session.regions[i];
		region->Append(wxString::Format("%zu. ", i + 1) + wxString::FromUTF8(r.reference) + wxString::Format(" (%zu)", r.indices.size()));
	}
	region->SetSelection(active);
	InspectRegion();
}

void ShrinkwrapDialog::InspectRegion() {
	UpdateRegion();
	int n = region->GetSelection();
	if (n > 0) {
		auto& r = session.regions[n - 1];
		editing = true;
		reference->SetSelection(ReferenceIndex(r.reference));
		reach->SetValue(r.distance);
		influence->SetValue(r.weight);
		behavior->SetSelection(r.rigid ? 2 : r.mode == Mode::Snap ? 1 : 0);
		editing = false;
	}
}

bool ShrinkwrapDialog::BindSet(const std::vector<RegionSettings>& settings, std::vector<Region>& result) {
	return BindAttachments(settings, result, batch.Source(0).vertices, project, sourceMesh, edit, [&](const std::string& name) {
		int id = ReferenceIndex(name);
		return std::make_pair(id ? editorView.GetMesh(name) : nullptr, id);
	});
}

void ShrinkwrapDialog::DetachGroup() {
	int active = region->GetSelection(), index = group->GetSelection();
	if (active <= 0 || index <= 0)
		return;
	if (!DetachFromRegion(session.regions, active - 1, groups[index - 1])) {
		message->SetLabel(_("Cannot detach this group. Check the remaining attachment."));
		return;
	}
	RefreshRegions(0);
	ChooseGroup();
	PreviewResult();
}

void ShrinkwrapDialog::BindRegions(BindAction action) {
	int active = region->GetSelection();
	bool adding = action != BindAction::Update && action != BindAction::Rebind;
	// A selected tip often follows a different mesh from the rest of the strap.
	int id = action == BindAction::Remaining && active > 0 ? body->GetSelection() : reference->GetSelection();
	auto reject = [&](const wxString& reason) {
		InspectRegion();
		message->SetLabel(reason);
		message->SetToolTip(reason);
	};
	if (id <= 0 && (action != BindAction::Rebind || active > 0))
		return reject(_("Choose an attachment reference."));
	RegionSettings added;
	if (adding) {
		switch (action) {
			case BindAction::Unmasked:
				for (size_t i = 0; i < batch.Source(0).vertices.size(); ++i)
					if (batch.Mask(0).empty() || batch.Mask(0)[i] < 1)
						added.indices.push_back(i);
				break;
			case BindAction::Masked:
				if (masked.empty())
					return reject(_("Mask vertices in Outfit Studio or choose another region."));
				added.indices = masked;
				break;
			case BindAction::Cage:
				if (selected.empty())
					return reject(_("Select points in Lattice mode first."));
				added.indices = session.cage.InfluencedVertices(selected);
				break;
			case BindAction::Remaining:
				if (groups.empty())
					return reject(_("Define vertex groups under Preserve Shape first."));
				added.indices = RemainingGroups(groups, session.regions, batch.Source(0).vertices.size());
				break;
			case BindAction::Selected:
				if (!pattern || vertices.empty())
					return reject(_("Select vertices under Preserve Shape first."));
				added.indices = pattern->Expand(vertices);
				break;
			case BindAction::First:
			case BindAction::Last:
				if (!validSections)
					return reject(_("Set up the sections in Section path first."));
				added.indices = (action == BindAction::First ? session.sections.front() : session.sections.back()).members;
				break;
			default:
				return;
		}
		if (added.indices.empty())
			return reject(_("No vertices in this region. Try a different selection."));
		if ((GroupMode() || useMask->IsChecked()) && !masked.empty() && std::all_of(added.indices.begin(), added.indices.end(), [&](auto i) { return batch.Mask(0)[i] == 1; }))
			return reject(GroupMode() ? _("Select unmasked vertices.") : _("This region is protected. Clear Respect vertex mask to move it."));
		std::sort(added.indices.begin(), added.indices.end());
		for (auto& old : session.regions)
			for (auto i : old.indices)
				if (std::binary_search(added.indices.begin(), added.indices.end(), i))
					return reject(_("Attachment regions must not overlap."));
	}

	auto configure = [&](RegionSettings& r) {
		r.reference = names[id - 1];
		r.distance = reach->GetValue();
		r.weight = influence->GetValue();
		r.rigid = behavior->GetSelection() == 2;
		r.mode = behavior->GetSelection() == 1 ? Mode::Snap : Mode::Follow;
	};
	std::vector<RegionSettings> settings;
	if (adding) {
		configure(added);
		settings.push_back(std::move(added));
	}
	else {
		for (size_t i = 0; i < session.regions.size(); ++i) {
			bool current = active == int(i + 1);
			if (action == BindAction::Update && !current)
				continue;
			settings.push_back(session.regions[i]);
			if (current)
				configure(settings.back());
		}
	}
	std::vector<Region> next;
	if (settings.empty() || !BindSet(settings, next))
		return reject(_("Cannot bind attachment. Check the reference, bind distance and behavior."));
	if (adding) {
		session.regions.push_back(std::move(next.front()));
		active = int(session.regions.size());
		includeAttachments->SetValue(true);
	}
	else if (action == BindAction::Update)
		session.regions[active - 1] = std::move(next.front());
	else
		session.regions.swap(next);
	RefreshRegions(active);
	if (Picking() && adding) {
		pickVertices->SetValue(false);
		return ConfigureMode();
	}
	Points previous;
	if (action == BindAction::Rebind && target && !Picking())
		previous.assign(target->verts.get(), target->verts.get() + target->nVerts);
	PreviewResult();
	if (action == BindAction::Rebind) {
		auto count = session.regions.size();
		auto status = wxString::Format(wxPLURAL("Rebound %zu attachment.", "Rebound %zu attachments.", count), count);
		if (!message->GetLabel().empty())
			status += " " + message->GetLabel();
		else if (!previous.empty() && std::equal(previous.begin(), previous.end(), target->verts.get()))
			status += " " + _("Preview unchanged.");
		message->SetLabel(status);
		message->SetToolTip(status);
	}
}

void ShrinkwrapDialog::Slice(bool initial) {
	int c = contact->GetSelection();
	int count = int(rows->GetValue());
	// Try fewer intervals for short bands on creation. Never override a manual count.
	while (true) {
		validSections = bool(session.Slice(faces, along->GetSelection(), c / 2, c % 2 ? 1 : -1, count));
		if (validSections || !initial || count <= 2)
			break;
		count = std::max(2, count / 2);
	}
	if (initial && validSections) {
		editing = true;
		rows->SetValue(count);
		editing = false;
	}
	PreviewResult();
}

void ShrinkwrapDialog::PreviewResult() {
	if (!target || editing)
		return;
	int i = region->GetSelection();
	if (AttachmentControls() && i > 0)
		session.regions[i - 1].weight = influence->GetValue();
	ShowSurfaces();
	auto mode = PreviewMode(ModeSelected(), includeAttachments->IsChecked());
	PathOptions options;
	options.direction = DirectionMode();
	options.ray.direction = static_cast<AABBTree::RayDirection>(cast->GetSelection());
	bool keep = Direct() && preserve->IsChecked();
	options.ray.side = keep ? AABBTree::RaySide::TwoSided : static_cast<AABBTree::RaySide>(side->GetSelection());
	options.ray.maxDistance = distance->GetValue();
	options.offset = offset->GetValue();
	bool projecting = Direct() || (mode == Preview::Sections && options.direction != Direction::None);
	for (int k = 0; k < 3; ++k)
		options.axis[k] = axis[k]->GetValue();
	bool vector = UsesVector(options.direction);
	bool ray = options.direction != Direction::Nearest && options.direction != Direction::None;
	if (axis[0]->IsShown() != vector || cast->IsShown() != ray) {
		vectorRow->ShowItems(vector);
		castRow->ShowItems(ray);
		panel->Layout();
		panel->FitInside();
	}
	cast->Enable(projecting && options.direction != Direction::Nearest);
	for (auto field : std::initializer_list<wxWindow*>{distance, side, offset})
		field->Enable(projecting);
	int id = body->GetSelection();
	auto fail = [&](const wxString& reason) {
		ErrorText(reason);
		for (size_t j = 0; j < previews.size(); ++j)
			UpdatePreview(j, batch.Source(j).vertices);
		Draw();
	};
	bool attach = GroupMode() && includeAttachments->IsChecked() && !session.regions.empty();
	if (Picking())
		return fail({});
	if (projecting && UsesVector(options.direction) && options.axis.IsZero())
		return fail(_("Enter a nonzero projection direction."));
	if (mode == Preview::Sections && !validSections)
		return fail(_("Choose a valid strap axis and section count first."));
	if (projecting && id <= 0)
		return fail(_("Choose a projection surface."));
	if (projecting && id != prepared) {
		auto mesh = editorView.GetMesh(names[id - 1]);
		if (!mesh)
			return fail(_("Projection reference is missing."));
		auto s = ReadReference(*mesh, id);
		prepared = -1;
		if (!projection.Reset(std::move(s)))
			return fail(_("Invalid projection surface."));
		prepared = id;
	}
	if (Direct()) {
		auto status = GroupMode() && (!groups.empty() || attach)
						  ? batch.ProjectGroups(projection, options, groups, session, {}, attach)
						  : batch.Project(projection, options, keep ? 1.f : float(projectionInfluence->GetValue()), keep);
		if (!status && keep) {
			if (status.error == Error::Topology)
				return fail(GroupMode() ? _("Select a row of vertices and use Add group or Repeat.") : _("Select one shape to define vertex groups."));
			if (status.error == Error::Miss)
				return fail(_("Increase Max distance to reach the whole selection."));
			return fail(_("Check the selected groups and attachments."));
		}
		if (!status)
			return fail(_("Check the projection direction and mesh normals."));
	}
	else if (!session.Evaluate(mode, CageMode() ? strength->GetValue() : 0, {}, &projection, options, useMask->IsChecked() ? batch.Mask(0) : noMask))
		return fail(mode == Preview::Sections ? _("Check the attachment and sections.") : _("Check the attachment reference and region."));

	bool moved = false;
	for (size_t j = 0; j < previews.size(); ++j) {
		const auto& result = Direct() ? batch.Result(j) : session.Result();
		UpdatePreview(j, result);
		moved |= result != batch.Source(j).vertices;
	}
	if (!moved) {
		if (mode == Preview::Attached && !session.regions.empty() && !masked.empty() && useMask->IsChecked())
			ErrorText(_("No vertices moved. Check the vertex mask and attachment behavior."));
		else
			ErrorText(Direct() || !session.regions.empty() ? _("No vertices moved.") : wxString{});
		return Draw();
	}
	message->SetLabel("");
	message->UnsetToolTip();
	apply->Enable();
	Draw();
}

bool ShrinkwrapDialog::Changes(const std::vector<Mesh*>& meshes, std::vector<UndoStateShape>& changes) {
	if (Direct())
		return batch.Changes(meshes, changes);
	if (meshes.size() != 1 || !session.Changes(*meshes.front(), faces, changes.emplace_back()))
		return false;
	if (changes.back().pointStartState.empty())
		changes.clear();
	return true;
}

} // namespace AdaptiveShrinkwrap

void OutfitStudioFrame::OnAdaptiveShrinkwrap(wxCommandEvent&) {
	using namespace AdaptiveShrinkwrap;
	CloseBrushSettings();
	if (!ShapeSelectionCheck() || !activeItem || !activeItem->GetShape())
		return;
	if (project->bPose || !GetBusyReason().empty()) {
		wxMessageBox(_("Finish playback and leave pose mode first."), _("Shrinkwrap"), wxOK, this);
		return;
	}
	if (!editor.bEditSlider && !CheckEditableState(true))
		return;

	std::vector<nifly::NiShape*> shapes{activeItem->GetShape()};
	for (auto item : selectedItems)
		if (item && item->GetShape() && std::find(shapes.begin(), shapes.end(), item->GetShape()) == shapes.end())
			shapes.push_back(item->GetShape());

	auto state = std::make_unique<UndoStateProject>();
	std::vector<Mesh*> meshes;
	std::vector<std::string> names;
	ProjectionBatch batch;
	for (auto shape : shapes) {
		auto mesh = glView->GetMesh(shape->name.get());
		if (!mesh || mesh->nVerts != int(shape->GetNumVertices()) || !batch.Add(*mesh)) {
			wxMessageBox(_("Select shapes with valid triangles."), _("Shrinkwrap"), wxOK, this);
			return;
		}
		if (editor.bEditSlider && !SliderTarget(*project, editor, shape, *state)) {
			wxMessageBox(_("Edit a visible, nonzero position slider on outfit shapes."), _("Shrinkwrap"), wxOK, this);
			return;
		}
		meshes.push_back(mesh);
		names.push_back(mesh->shapeName);
	}
	{
		auto base = project->GetBaseShape();
		ShrinkwrapDialog dialog(this, *glView, meshes, batch, base ? glView->GetMesh(base->name.get()) : nullptr, *project, *state);
		if (!state->sliderName.empty())
			dialog.SetTitle(dialog.GetTitle() + " - " + wxString::FromUTF8(state->sliderName));
		// Keep editor accelerators and main viewport shortcuts out of the modal event loop.
		wxEventBlocker blockCommands(this, wxEVT_MENU);
		wxEventBlocker blockKeys(glView, wxEVT_CHAR_HOOK);
		if (dialog.ShowModal() != wxID_OK)
			return;
		bool valid = !project->bPose && activeItem && activeItem->GetShape() == shapes.front();
		for (size_t i = 0; valid && i < shapes.size(); ++i) {
			UndoStateProject current;
			valid = glView->GetMesh(names[i]) == meshes[i] && project->GetWorkNif()->FindBlockByName<nifly::NiShape>(names[i]) == shapes[i];
			if (state->sliderName.empty())
				valid = valid && !editor.bEditSlider && project->AllSlidersZero();
			else
				valid = valid && SliderTarget(*project, editor, shapes[i], current) && current.sliderName == state->sliderName && current.sliderscale == state->sliderscale;
		}
		if (!valid || !dialog.Changes(meshes, state->usss)) {
			wxMessageBox(_("The selection changed or the result is invalid."), _("Shrinkwrap"), wxOK, this);
			return;
		}
	}
	if (state->usss.empty())
		return;
	if (!state->sliderName.empty()) {
		std::vector<nifly::NiShape*> changed;
		// Reject shared morph storage before localizing or writing any shape.
		SliderTransferBatch writes;
		writes.name = state->sliderName;
		std::vector<SliderTransferTarget> targets;
		for (auto& change : state->usss) {
			auto shape = project->GetWorkNif()->FindBlockByName<nifly::NiShape>(change.shapeName);
			changed.push_back(shape);
			writes.targets.push_back({targets.size(), 0, {}});
			targets.emplace_back().shape = shape;
		}
		if (!ProjectOperations(*project, editor).ValidateTransferWrites({writes}, targets).ok) {
			wxMessageBox(_("The selected shapes need separate slider data."), _("Shrinkwrap"), wxOK, this);
			return;
		}
		if (!ConfirmSliderDataLocalForEdit(changed, {state->sliderName}))
			return;
	}
	glView->ApplyUndoState(glView->GetUndoHistory()->PushState(std::move(state)), false);
	UpdateUndoTools();
	SetPendingChanges();
}
